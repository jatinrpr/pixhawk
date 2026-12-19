#include "bldc/safety_monitor.hpp"

#include <algorithm>
#include <cmath>

namespace bldc {

SafetyMonitor::SafetyMonitor(const SafetyConfig& config) : config_(config) {
    configure(config);
}

void SafetyMonitor::configure(const SafetyConfig& config) {
    config_ = config;
    if (config_.fault_debounce_ticks == 0) {
        config_.fault_debounce_ticks = 1;
    }
}

void SafetyMonitor::reset_all() {
    fault_latched_ = false;
    latched_system_faults_ = kFaultNone;
    latched_motor_faults_.fill(kFaultNone);
    overspeed_ticks_.fill(0);
    overcurrent_ticks_.fill(0);
    overtemp_ticks_.fill(0);
    stall_timer_s_.fill(0.0f);
    undervoltage_ticks_ = 0;
}

bool SafetyMonitor::try_reset_latched(const SystemInputs& inputs, const Command& cmd) {
    if (inputs.kill_switch || cmd.mode == ControlMode::EmergencyStop) {
        return false;
    }
    if (inputs.vehicle_armed && cmd.mode != ControlMode::Disarmed) {
        // Require explicit disarm or disarmed command mode before clearing a latched fault.
        return false;
    }
    reset_all();
    return true;
}

bool SafetyMonitor::update_debounce(uint32_t& counter, bool condition, uint32_t threshold) {
    if (condition) {
        if (counter < threshold) {
            ++counter;
        }
    } else {
        counter = 0;
    }
    return counter >= threshold;
}

SafetyReport SafetyMonitor::evaluate(
    uint8_t motor_count,
    const SystemInputs& inputs,
    const Command& cmd,
    const std::array<float, kMaxMotors>& prev_pwm_us,
    const std::array<bool, kMaxMotors>& motor_active,
    float dt_s) {
    SafetyReport report{};
    const uint8_t count = std::min<uint8_t>(motor_count, static_cast<uint8_t>(kMaxMotors));
    const float safe_dt = (std::isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;

    if (cmd.reset_faults && fault_latched_) {
        (void)try_reset_latched(inputs, cmd);
    }

    // Immediate kill-switch or explicit emergency stop latches shutdown.
    if (inputs.kill_switch || cmd.mode == ControlMode::EmergencyStop) {
        latched_system_faults_ |= kFaultKillSwitch;
        fault_latched_ = true;
    }

    // Disarm interlock prevents output when vehicle is not armed (non-latching).
    const bool wants_output = (cmd.mode != ControlMode::Disarmed) && (cmd.mode != ControlMode::EmergencyStop);
    if (wants_output && !inputs.vehicle_armed) {
        report.system_faults |= kFaultDisarmedInterlock;
        report.shutdown_required = true;
    }

    // Command heartbeat watchdog.
    if (wants_output && config_.cmd_timeout_s > 0.0f) {
        const float cmd_age_s = inputs.timestamp_s - cmd.timestamp_s;
        if (!std::isfinite(cmd_age_s) || cmd_age_s > config_.cmd_timeout_s) {
            report.system_faults |= kFaultCmdTimeout;
            report.shutdown_required = true;
        }
    }

    // DC bus undervoltage protection (latching).
    const bool uv_cond = inputs.voltage_valid &&
                         (!std::isfinite(inputs.bus_voltage_v) || inputs.bus_voltage_v < config_.min_voltage_v);
    if (update_debounce(undervoltage_ticks_, uv_cond, config_.fault_debounce_ticks)) {
        latched_system_faults_ |= kFaultUndervoltage;
        fault_latched_ = true;
    }

    // Per-motor fault monitoring.
    for (uint8_t i = 0; i < count; ++i) {
        const MotorFeedback& fb = inputs.feedback[i];
        const bool active = motor_active[i] && wants_output && inputs.vehicle_armed;

        if (!std::isfinite(cmd.target_pwm_us[i]) || !std::isfinite(cmd.target_rpm[i])) {
            latched_motor_faults_[i] |= kFaultInvalidInput;
            fault_latched_ = true;
            continue;
        }

        if (cmd.mode == ControlMode::RpmControl && active) {
            const float fb_age_s = inputs.timestamp_s - fb.last_update_s;
            if (!fb.valid || !std::isfinite(fb_age_s) || fb_age_s > config_.feedback_timeout_s) {
                report.motor_faults[i] |= kFaultFeedbackTimeout;
                report.shutdown_required = true;
            }
        }

        if (fb.valid) {
            const bool finite_fb = std::isfinite(fb.measured_rpm) && std::isfinite(fb.current_a) &&
                                   std::isfinite(fb.temperature_c);
            if (!finite_fb) {
                latched_motor_faults_[i] |= kFaultInvalidInput;
                fault_latched_ = true;
                continue;
            }

            if (update_debounce(overspeed_ticks_[i], fb.measured_rpm > config_.max_rpm, config_.fault_debounce_ticks)) {
                latched_motor_faults_[i] |= kFaultOverspeed;
                fault_latched_ = true;
            }

            if (update_debounce(overcurrent_ticks_[i], fb.current_a > config_.max_current_a,
                                config_.fault_debounce_ticks)) {
                latched_motor_faults_[i] |= kFaultOvercurrent;
                fault_latched_ = true;
            }

            if (update_debounce(overtemp_ticks_[i], fb.temperature_c > config_.max_temp_c,
                                config_.fault_debounce_ticks)) {
                latched_motor_faults_[i] |= kFaultOvertemp;
                fault_latched_ = true;
            }

            // Stall detection: sustained high PWM with near-zero RPM.
            const bool stalled = active && (prev_pwm_us[i] >= config_.stall_pwm_threshold_us) &&
                                 (fb.measured_rpm < config_.stall_rpm_threshold);
            if (stalled) {
                stall_timer_s_[i] += safe_dt;
                if (stall_timer_s_[i] >= config_.stall_timeout_s) {
                    latched_motor_faults_[i] |= kFaultStall;
                    fault_latched_ = true;
                }
            } else {
                stall_timer_s_[i] = 0.0f;
            }
        } else {
            overspeed_ticks_[i] = 0;
            overcurrent_ticks_[i] = 0;
            overtemp_ticks_[i] = 0;
            stall_timer_s_[i] = 0.0f;
        }
    }

    report.system_faults |= latched_system_faults_;
    for (uint8_t i = 0; i < count; ++i) {
        report.motor_faults[i] |= latched_motor_faults_[i];
        if (report.motor_faults[i] != kFaultNone) {
            report.shutdown_required = true;
        }
    }

    report.fault_latched = fault_latched_;
    if (fault_latched_ || report.system_faults != kFaultNone) {
        report.shutdown_required = true;
    }

    return report;
}

}  // namespace bldc
