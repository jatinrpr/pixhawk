#include "bldc/bldc_controller.hpp"

#include <algorithm>
#include <cmath>

namespace bldc {

const char* mode_to_string(ControlMode mode) {
    switch (mode) {
        case ControlMode::Disarmed:
            return "DISARMED";
        case ControlMode::IndividualTest:
            return "INDIVIDUAL_TEST";
        case ControlMode::MultiMotorTest:
            return "MULTI_MOTOR_TEST";
        case ControlMode::ThrottleRamp:
            return "THROTTLE_RAMP";
        case ControlMode::RpmControl:
            return "RPM_CONTROL";
        case ControlMode::EmergencyStop:
            return "EMERGENCY_STOP";
    }
    return "UNKNOWN";
}

const char* first_fault_to_string(uint32_t flags) {
    if (flags == kFaultNone) {
        return "NONE";
    }
    if (has_fault(flags, kFaultKillSwitch)) {
        return "KILL_SWITCH";
    }
    if (has_fault(flags, kFaultDisarmedInterlock)) {
        return "DISARMED_INTERLOCK";
    }
    if (has_fault(flags, kFaultCmdTimeout)) {
        return "CMD_TIMEOUT";
    }
    if (has_fault(flags, kFaultFeedbackTimeout)) {
        return "FEEDBACK_TIMEOUT";
    }
    if (has_fault(flags, kFaultOverspeed)) {
        return "OVERSPEED";
    }
    if (has_fault(flags, kFaultOvercurrent)) {
        return "OVERCURRENT";
    }
    if (has_fault(flags, kFaultOvertemp)) {
        return "OVERTEMP";
    }
    if (has_fault(flags, kFaultUndervoltage)) {
        return "UNDERVOLTAGE";
    }
    if (has_fault(flags, kFaultStall)) {
        return "STALL";
    }
    if (has_fault(flags, kFaultInvalidInput)) {
        return "INVALID_INPUT";
    }
    return "UNKNOWN_FAULT";
}

BldcController::BldcController() {
    configure(ControllerConfig{});
}

BldcController::BldcController(const ControllerConfig& config) {
    configure(config);
}

void BldcController::configure(const ControllerConfig& config) {
    config_ = config;
    config_.motor_count = std::clamp<uint8_t>(config_.motor_count, 1, static_cast<uint8_t>(kMaxMotors));
    if (config_.pwm_idle_us < config_.pwm_disarmed_us) {
        config_.pwm_idle_us = config_.pwm_disarmed_us;
    }
    if (config_.pwm_max_us < config_.pwm_idle_us) {
        config_.pwm_max_us = config_.pwm_idle_us;
    }
    if (config_.rpm_max <= config_.rpm_idle) {
        config_.rpm_max = config_.rpm_idle + 100.0f;
    }

    safety_.configure(config_.safety);

    RampConfig rpm_ramp_cfg{config_.rpm_ramp_up_per_s, config_.rpm_ramp_down_per_s};
    for (std::size_t i = 0; i < kMaxMotors; ++i) {
        rpm_pids_[i].configure(config_.rpm_pid);
        pwm_ramps_[i].configure(config_.pwm_ramp);
        rpm_ramps_[i].configure(rpm_ramp_cfg);
    }

    status_.motor_count = config_.motor_count;
    reset();
}

void BldcController::reset_loop_states() {
    for (std::size_t i = 0; i < kMaxMotors; ++i) {
        rpm_pids_[i].reset();
        pwm_ramps_[i].reset(config_.pwm_disarmed_us);
        rpm_ramps_[i].reset(0.0f);
        prev_pwm_us_[i] = config_.pwm_disarmed_us;
    }
    ramp_phase_ = RampPhase::Idle;
    ramp_hold_elapsed_s_ = 0.0f;
}

void BldcController::reset() {
    safety_.reset_all();
    reset_loop_states();
    last_mode_ = ControlMode::Disarmed;

    status_ = ControllerStatus{};
    status_.motor_count = config_.motor_count;
    status_.active_mode = ControlMode::Disarmed;
    for (std::size_t i = 0; i < kMaxMotors; ++i) {
        status_.motors[i].commanded_pwm_us = config_.pwm_disarmed_us;
    }
}

float BldcController::rpm_to_feedforward_pwm(float target_rpm) const {
    if (!std::isfinite(target_rpm) || target_rpm <= 0.0f) {
        return config_.pwm_disarmed_us;
    }
    const float span_rpm = config_.rpm_max - config_.rpm_idle;
    const float clamped = std::clamp(target_rpm, 0.0f, config_.rpm_max);
    if (clamped <= config_.rpm_idle) {
        const float frac = clamped / std::max(config_.rpm_idle, 1.0f);
        return config_.pwm_disarmed_us + frac * (config_.pwm_idle_us - config_.pwm_disarmed_us);
    }
    const float frac = (clamped - config_.rpm_idle) / span_rpm;
    return config_.pwm_idle_us + frac * (config_.pwm_max_us - config_.pwm_idle_us);
}

bool BldcController::is_motor_selected(const Command& cmd, uint8_t motor_idx) const {
    if (motor_idx >= config_.motor_count) {
        return false;
    }
    if (cmd.mode == ControlMode::IndividualTest) {
        return motor_idx == cmd.target_motor_id;
    }
    return (cmd.motor_mask & static_cast<uint8_t>(1U << motor_idx)) != 0U;
}

void BldcController::force_safe_outputs(const SystemInputs& inputs, const SafetyReport& report, ControlMode mode) {
    reset_loop_states();
    status_.active_mode = mode;
    status_.armed = false;
    status_.fault_latched = report.fault_latched;
    status_.ramp_complete = false;
    status_.bus_voltage_v = inputs.bus_voltage_v;
    status_.system_faults = report.system_faults;

    for (std::size_t i = 0; i < kMaxMotors; ++i) {
        status_.motors[i].commanded_pwm_us = config_.pwm_disarmed_us;
        status_.motors[i].ramped_target_rpm = 0.0f;
        status_.motors[i].measured_rpm = inputs.feedback[i].valid ? inputs.feedback[i].measured_rpm : 0.0f;
        status_.motors[i].pid_correction_us = 0.0f;
        status_.motors[i].fault_flags = report.motor_faults[i];
        status_.motors[i].active = false;
    }
}

ControllerStatus BldcController::update(const Command& cmd, const SystemInputs& inputs, float dt_s) {
    const float safe_dt = (std::isfinite(dt_s) && dt_s > 0.0f) ? dt_s : 0.0f;

    std::array<bool, kMaxMotors> motor_active{};
    for (uint8_t i = 0; i < config_.motor_count; ++i) {
        motor_active[i] = (cmd.mode != ControlMode::Disarmed) &&
                          (cmd.mode != ControlMode::EmergencyStop) &&
                          is_motor_selected(cmd, i);
    }

    const SafetyReport report = safety_.evaluate(
        config_.motor_count, inputs, cmd, prev_pwm_us_, motor_active, safe_dt);

    if (report.shutdown_required) {
        const ControlMode safe_mode = report.fault_latched ? ControlMode::EmergencyStop : ControlMode::Disarmed;
        force_safe_outputs(inputs, report, safe_mode);
        last_mode_ = safe_mode;
        return status_;
    }

    if (cmd.mode == ControlMode::Disarmed) {
        force_safe_outputs(inputs, report, ControlMode::Disarmed);
        last_mode_ = ControlMode::Disarmed;
        return status_;
    }

    // Reset ramp sweep state machine when entering ThrottleRamp mode.
    if (cmd.mode == ControlMode::ThrottleRamp && last_mode_ != ControlMode::ThrottleRamp) {
        ramp_phase_ = RampPhase::RampingUp;
        ramp_hold_elapsed_s_ = 0.0f;
    } else if (cmd.mode != ControlMode::ThrottleRamp) {
        ramp_phase_ = RampPhase::Idle;
        ramp_hold_elapsed_s_ = 0.0f;
    }

    // Reset integrators when transitioning into closed-loop RPM mode.
    if (cmd.mode == ControlMode::RpmControl && last_mode_ != ControlMode::RpmControl) {
        for (std::size_t i = 0; i < kMaxMotors; ++i) {
            rpm_pids_[i].reset();
            const float seed_rpm = inputs.feedback[i].valid ? std::max(0.0f, inputs.feedback[i].measured_rpm) : 0.0f;
            rpm_ramps_[i].reset(seed_rpm);
        }
    }

    status_.motor_count = config_.motor_count;
    status_.active_mode = cmd.mode;
    status_.armed = inputs.vehicle_armed;
    status_.fault_latched = false;
    status_.bus_voltage_v = inputs.bus_voltage_v;
    status_.system_faults = report.system_faults;
    status_.ramp_complete = false;

    bool any_ramp_still_moving = false;
    const float hold_duration_s = std::max(0.0f, cmd.ramp_hold_s);

    for (uint8_t i = 0; i < kMaxMotors; ++i) {
        MotorOutputState& out = status_.motors[i];
        out.fault_flags = report.motor_faults[i];
        out.measured_rpm = inputs.feedback[i].valid ? inputs.feedback[i].measured_rpm : 0.0f;

        if (!motor_active[i]) {
            rpm_pids_[i].reset();
            rpm_ramps_[i].reset(0.0f);
            pwm_ramps_[i].reset(config_.pwm_disarmed_us);
            out.commanded_pwm_us = config_.pwm_disarmed_us;
            out.ramped_target_rpm = 0.0f;
            out.pid_correction_us = 0.0f;
            out.active = false;
            prev_pwm_us_[i] = config_.pwm_disarmed_us;
            continue;
        }

        out.active = true;

        if (cmd.mode == ControlMode::RpmControl) {
            const float clamped_rpm = std::clamp(cmd.target_rpm[i], 0.0f, config_.rpm_max);
            const float ramped_rpm = rpm_ramps_[i].update(clamped_rpm, safe_dt);
            const float ff_pwm = rpm_to_feedforward_pwm(ramped_rpm);

            if (ramped_rpm <= 0.0f && clamped_rpm <= 0.0f) {
                rpm_pids_[i].reset();
                out.commanded_pwm_us = config_.pwm_disarmed_us;
                out.pid_correction_us = 0.0f;
            } else {
                const float pid_pwm = rpm_pids_[i].update(ramped_rpm, out.measured_rpm, safe_dt, ff_pwm);
                out.commanded_pwm_us = std::clamp(pid_pwm, config_.pwm_idle_us, config_.pwm_max_us);
                out.pid_correction_us = rpm_pids_[i].last_correction();
            }
            out.ramped_target_rpm = ramped_rpm;
        } else if (cmd.mode == ControlMode::ThrottleRamp) {
            const float target_hi = std::clamp(cmd.target_pwm_us[i], config_.pwm_disarmed_us, config_.pwm_max_us);
            float goal_pwm = config_.pwm_disarmed_us;
            if (ramp_phase_ == RampPhase::RampingUp || ramp_phase_ == RampPhase::Holding) {
                goal_pwm = target_hi;
            }
            const float ramped_pwm = pwm_ramps_[i].update(goal_pwm, safe_dt);
            if (std::fabs(ramped_pwm - goal_pwm) > 0.5f) {
                any_ramp_still_moving = true;
            }
            out.commanded_pwm_us = std::clamp(ramped_pwm, config_.pwm_disarmed_us, config_.pwm_max_us);
            out.ramped_target_rpm = 0.0f;
            out.pid_correction_us = 0.0f;
        } else {
            // IndividualTest or MultiMotorTest (open-loop slew-limited PWM).
            const float clamped_target = std::clamp(cmd.target_pwm_us[i], config_.pwm_disarmed_us, config_.pwm_max_us);
            const float ramped_pwm = pwm_ramps_[i].update(clamped_target, safe_dt);
            out.commanded_pwm_us = std::clamp(ramped_pwm, config_.pwm_disarmed_us, config_.pwm_max_us);
            out.ramped_target_rpm = 0.0f;
            out.pid_correction_us = 0.0f;
        }

        prev_pwm_us_[i] = out.commanded_pwm_us;
    }

    if (cmd.mode == ControlMode::ThrottleRamp) {
        if (ramp_phase_ == RampPhase::RampingUp && !any_ramp_still_moving) {
            ramp_phase_ = RampPhase::Holding;
            ramp_hold_elapsed_s_ = 0.0f;
        } else if (ramp_phase_ == RampPhase::Holding) {
            ramp_hold_elapsed_s_ += safe_dt;
            if (ramp_hold_elapsed_s_ >= hold_duration_s) {
                ramp_phase_ = RampPhase::RampingDown;
            }
        } else if (ramp_phase_ == RampPhase::RampingDown && !any_ramp_still_moving) {
            ramp_phase_ = RampPhase::Complete;
        }
        status_.ramp_complete = (ramp_phase_ == RampPhase::Complete);
    }

    last_mode_ = cmd.mode;
    return status_;
}

}  // namespace bldc
