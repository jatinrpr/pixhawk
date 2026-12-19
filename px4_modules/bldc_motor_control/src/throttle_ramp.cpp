#include "bldc/throttle_ramp.hpp"

#include <algorithm>
#include <cmath>

namespace bldc {

ThrottleRamp::ThrottleRamp(const RampConfig& config, float initial_value)
    : config_(config), current_(std::isfinite(initial_value) ? initial_value : 0.0f) {}

void ThrottleRamp::configure(const RampConfig& config) {
    config_.max_rise_per_s = std::max(0.0f, config.max_rise_per_s);
    config_.max_fall_per_s = std::max(0.0f, config.max_fall_per_s);
}

void ThrottleRamp::reset(float value) {
    current_ = std::isfinite(value) ? value : 0.0f;
}

float ThrottleRamp::update(float target, float dt_s) {
    if (!std::isfinite(target) || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return current_;
    }

    const float delta = target - current_;
    if (delta > 0.0f) {
        const float max_step = config_.max_rise_per_s * dt_s;
        current_ += std::min(delta, max_step);
    } else if (delta < 0.0f) {
        const float max_step = config_.max_fall_per_s * dt_s;
        current_ -= std::min(-delta, max_step);
    }

    return current_;
}

}  // namespace bldc
