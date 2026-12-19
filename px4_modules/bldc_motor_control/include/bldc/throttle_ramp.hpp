#pragma once

#include "bldc/types.hpp"

namespace bldc {

/**
 * Asymmetric slew-rate limiter used to ramp BLDC throttle (PWM us)
 * and closed-loop target RPM smoothly during spin-up and spin-down.
 */
class ThrottleRamp {
public:
    ThrottleRamp() = default;
    explicit ThrottleRamp(const RampConfig& config, float initial_value = 0.0f);

    void configure(const RampConfig& config);
    void reset(float value);
    float update(float target, float dt_s);

    float value() const { return current_; }

private:
    RampConfig config_{};
    float current_ = 0.0f;
};

}  // namespace bldc
