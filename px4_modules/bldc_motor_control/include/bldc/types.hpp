#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace bldc {

inline constexpr std::size_t kMaxMotors = 8;

enum class ControlMode : uint8_t {
    Disarmed = 0,
    IndividualTest = 1,
    MultiMotorTest = 2,
    ThrottleRamp = 3,
    RpmControl = 4,
    EmergencyStop = 5,
};

enum FaultFlag : uint32_t {
    kFaultNone = 0U,
    kFaultKillSwitch = 1U << 0,
    kFaultDisarmedInterlock = 1U << 1,
    kFaultCmdTimeout = 1U << 2,
    kFaultFeedbackTimeout = 1U << 3,
    kFaultOverspeed = 1U << 4,
    kFaultOvercurrent = 1U << 5,
    kFaultOvertemp = 1U << 6,
    kFaultUndervoltage = 1U << 7,
    kFaultStall = 1U << 8,
    kFaultInvalidInput = 1U << 9,
};

struct PidConfig {
    float kp = 0.08f;                    // PWM us per RPM error
    float ki = 0.12f;                    // PWM us per (RPM * s)
    float kd = 0.002f;                   // PWM us per (RPM / s)
    float output_min = -400.0f;          // Min PID correction (us)
    float output_max = 400.0f;           // Max PID correction (us)
    float integral_min = -250.0f;        // Min clamped integral contribution (us)
    float integral_max = 250.0f;         // Max clamped integral contribution (us)
    float derivative_filter_hz = 15.0f;  // First-order LPF cutoff for D term
};

struct RampConfig {
    float max_rise_per_s = 300.0f;  // Acceleration slew limit
    float max_fall_per_s = 500.0f;  // Deceleration slew limit
};

struct SafetyConfig {
    float max_rpm = 10000.0f;
    float max_current_a = 35.0f;
    float max_temp_c = 85.0f;
    float min_voltage_v = 13.2f;
    float cmd_timeout_s = 1.0f;
    float feedback_timeout_s = 0.5f;
    float stall_pwm_threshold_us = 1300.0f;
    float stall_rpm_threshold = 300.0f;
    float stall_timeout_s = 0.75f;
    uint32_t fault_debounce_ticks = 3;
};

struct ControllerConfig {
    uint8_t motor_count = 4;
    float pwm_disarmed_us = 1000.0f;
    float pwm_idle_us = 1100.0f;
    float pwm_max_us = 1950.0f;
    float rpm_idle = 1200.0f;
    float rpm_max = 9000.0f;
    float rpm_ramp_up_per_s = 3500.0f;
    float rpm_ramp_down_per_s = 5000.0f;
    RampConfig pwm_ramp{};
    PidConfig rpm_pid{};
    SafetyConfig safety{};
};

struct MotorFeedback {
    float measured_rpm = 0.0f;
    float current_a = 0.0f;
    float temperature_c = 25.0f;
    float last_update_s = 0.0f;
    bool valid = false;
};

struct SystemInputs {
    float timestamp_s = 0.0f;
    float bus_voltage_v = 16.8f;
    bool voltage_valid = true;
    bool vehicle_armed = false;
    bool kill_switch = false;
    std::array<MotorFeedback, kMaxMotors> feedback{};
};

struct Command {
    ControlMode mode = ControlMode::Disarmed;
    uint8_t target_motor_id = 0;
    uint8_t motor_mask = 0x0F;
    float timestamp_s = 0.0f;
    float ramp_hold_s = 2.0f;
    bool reset_faults = false;
    std::array<float, kMaxMotors> target_pwm_us{};
    std::array<float, kMaxMotors> target_rpm{};
};

struct MotorOutputState {
    float commanded_pwm_us = 1000.0f;
    float ramped_target_rpm = 0.0f;
    float measured_rpm = 0.0f;
    float pid_correction_us = 0.0f;
    uint32_t fault_flags = kFaultNone;
    bool active = false;
};

struct ControllerStatus {
    uint8_t motor_count = 4;
    ControlMode active_mode = ControlMode::Disarmed;
    bool armed = false;
    bool fault_latched = false;
    bool ramp_complete = false;
    float bus_voltage_v = 0.0f;
    uint32_t system_faults = kFaultNone;
    std::array<MotorOutputState, kMaxMotors> motors{};
};

inline constexpr bool has_fault(uint32_t mask, FaultFlag flag) {
    return (mask & static_cast<uint32_t>(flag)) != 0U;
}

const char* mode_to_string(ControlMode mode);
const char* first_fault_to_string(uint32_t flags);

}  // namespace bldc
