#pragma once

#include "bldc/types.hpp"

namespace bldc {

/**
 * Closed-loop PID controller designed for BLDC RPM regulation:
 * - Derivative computed on measurement to eliminate setpoint derivative kick.
 * - First-order low-pass filter on derivative term to suppress tach noise.
 * - Conditional integration anti-windup and hard integral clamping.
 * - Safe handling of non-finite inputs and non-positive dt.
 */
class PidController {
public:
    PidController() = default;
    explicit PidController(const PidConfig& config);

    void configure(const PidConfig& config);
    void reset();

    float update(float setpoint, float measurement, float dt_s, float feedforward = 0.0f);

    float last_output() const { return last_output_; }
    float last_correction() const { return last_correction_; }
    float integrator_state() const { return integral_; }

private:
    PidConfig config_{};
    float integral_ = 0.0f;
    float prev_measurement_ = 0.0f;
    float filtered_derivative_ = 0.0f;
    float last_output_ = 0.0f;
    float last_correction_ = 0.0f;
    bool initialized_ = false;
};

}  // namespace bldc
