#pragma once

#include <array>
#include <cstdint>

#include "bldc/pid_controller.hpp"
#include "bldc/safety_monitor.hpp"
#include "bldc/throttle_ramp.hpp"
#include "bldc/types.hpp"

namespace bldc {

/**
 * Multi-motor BLDC coordinator supporting:
 * - Individual motor bench testing (one motor energized, all others disarmed)
 * - Synchronized multi-motor testing via bitmask
 * - Automated throttle ramp-up / hold / ramp-down sweeps
 * - Closed-loop PID + feedforward RPM regulation
 * - Hardware/software safety constraints with latched automatic shutdown
 */
class BldcController {
public:
    BldcController();
    explicit BldcController(const ControllerConfig& config);

    void configure(const ControllerConfig& config);
    void reset();

    ControllerStatus update(const Command& cmd, const SystemInputs& inputs, float dt_s);

    const ControllerConfig& config() const { return config_; }
    const ControllerStatus& status() const { return status_; }
    float rpm_to_feedforward_pwm(float target_rpm) const;

private:
    enum class RampPhase : uint8_t {
        Idle = 0,
        RampingUp = 1,
        Holding = 2,
        RampingDown = 3,
        Complete = 4,
    };

    void force_safe_outputs(const SystemInputs& inputs, const SafetyReport& report, ControlMode mode);
    void reset_loop_states();
    bool is_motor_selected(const Command& cmd, uint8_t motor_idx) const;

    ControllerConfig config_{};
    SafetyMonitor safety_{};
    std::array<PidController, kMaxMotors> rpm_pids_{};
    std::array<ThrottleRamp, kMaxMotors> pwm_ramps_{};
    std::array<ThrottleRamp, kMaxMotors> rpm_ramps_{};
    std::array<float, kMaxMotors> prev_pwm_us_{};

    ControllerStatus status_{};
    RampPhase ramp_phase_ = RampPhase::Idle;
    float ramp_hold_elapsed_s_ = 0.0f;
    ControlMode last_mode_ = ControlMode::Disarmed;
};

}  // namespace bldc
