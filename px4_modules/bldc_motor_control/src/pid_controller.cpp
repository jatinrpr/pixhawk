#include "bldc/pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace bldc {

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;
}  // namespace

PidController::PidController(const PidConfig& config) : config_(config) {}

void PidController::configure(const PidConfig& config) {
    config_ = config;
    if (config_.integral_min > config_.integral_max) {
        std::swap(config_.integral_min, config_.integral_max);
    }
    if (config_.output_min > config_.output_max) {
        std::swap(config_.output_min, config_.output_max);
    }
}

void PidController::reset() {
    integral_ = 0.0f;
    prev_measurement_ = 0.0f;
    filtered_derivative_ = 0.0f;
    last_output_ = 0.0f;
    last_correction_ = 0.0f;
    initialized_ = false;
}

float PidController::update(float setpoint, float measurement, float dt_s, float feedforward) {
    if (!std::isfinite(setpoint) || !std::isfinite(measurement) || !std::isfinite(feedforward) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return last_output_;
    }

    const float error = setpoint - measurement;
    const float p_term = config_.kp * error;

    // Derivative on measurement avoids kick when RPM setpoint steps abruptly.
    float raw_deriv = 0.0f;
    if (initialized_) {
        raw_deriv = -(measurement - prev_measurement_) / dt_s;
    } else {
        initialized_ = true;
    }
    prev_measurement_ = measurement;

    if (config_.derivative_filter_hz > 0.0f) {
        const float rc = 1.0f / (kTwoPi * config_.derivative_filter_hz);
        const float alpha = dt_s / (rc + dt_s);
        filtered_derivative_ += alpha * (raw_deriv - filtered_derivative_);
    } else {
        filtered_derivative_ = raw_deriv;
    }

    const float d_term = config_.kd * filtered_derivative_;

    // Conditional integration anti-windup: freeze integral if correction is saturated
    // in the same direction as the current tracking error.
    const float pre_i = p_term + config_.ki * integral_ + d_term;
    const bool saturating_high = (pre_i >= config_.output_max) && (error > 0.0f);
    const bool saturating_low = (pre_i <= config_.output_min) && (error < 0.0f);

    if (!saturating_high && !saturating_low && config_.ki > 0.0f) {
        integral_ += error * dt_s;
        // Clamp integral contribution in output units so tuning Ki doesn't break bounds.
        const float i_contrib = std::clamp(config_.ki * integral_, config_.integral_min, config_.integral_max);
        integral_ = i_contrib / config_.ki;
    }

    const float i_term = config_.ki * integral_;
    const float correction = std::clamp(p_term + i_term + d_term, config_.output_min, config_.output_max);

    last_correction_ = correction;
    last_output_ = feedforward + correction;
    return last_output_;
}

}  // namespace bldc
