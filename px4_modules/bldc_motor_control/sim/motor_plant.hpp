#pragma once

#include <algorithm>
#include <cmath>

#include "bldc/types.hpp"

namespace bldc::sim {

struct PlantParams {
    float pwm_disarmed_us = 1000.0f;
    float pwm_idle_us = 1100.0f;
    float pwm_max_us = 1950.0f;
    float rpm_idle = 1200.0f;
    float rpm_max = 9000.0f;
    float time_constant_s = 0.12f;      // Mechanical lag
    float nominal_voltage_v = 16.8f;    // 4S LiPo nominal
    float load_rpm_drop = 0.0f;         // Simulated external torque/gust disturbance
    float ambient_temp_c = 25.0f;
    bool mechanically_stalled = false;
};

/**
 * First-order electro-mechanical BLDC motor + ESC plant model used purely for
 * off-target C++ unit tests and bench simulation demos.
 */
class MotorPlant {
public:
    MotorPlant() : temperature_c_(params_.ambient_temp_c) {}
    explicit MotorPlant(const PlantParams& params)
        : params_(params), temperature_c_(params.ambient_temp_c) {}

    void set_load_disturbance(float rpm_drop) { params_.load_rpm_drop = rpm_drop; }
    void set_stalled(bool stalled) { params_.mechanically_stalled = stalled; }
    void set_temperature(float temp_c) { temperature_c_ = temp_c; }

    MotorFeedback step(float pwm_us, float bus_voltage_v, float dt_s, float now_s) {
        const float voltage_scale = std::clamp(bus_voltage_v / params_.nominal_voltage_v, 0.3f, 1.3f);

        float steady_rpm = 0.0f;
        if (pwm_us > params_.pwm_disarmed_us + 20.0f) {
            if (pwm_us <= params_.pwm_idle_us) {
                const float frac = (pwm_us - params_.pwm_disarmed_us) /
                                   std::max(1.0f, params_.pwm_idle_us - params_.pwm_disarmed_us);
                steady_rpm = frac * params_.rpm_idle * voltage_scale;
            } else {
                const float frac = (pwm_us - params_.pwm_idle_us) /
                                   std::max(1.0f, params_.pwm_max_us - params_.pwm_idle_us);
                steady_rpm = (params_.rpm_idle + frac * (params_.rpm_max - params_.rpm_idle)) * voltage_scale;
            }
            steady_rpm = std::max(0.0f, steady_rpm - params_.load_rpm_drop);
        }

        if (params_.mechanically_stalled) {
            steady_rpm = 0.0f;
        }

        const float alpha = dt_s / (std::max(0.005f, params_.time_constant_s) + dt_s);
        rpm_ += alpha * (steady_rpm - rpm_);
        if (rpm_ < 1.0f) {
            rpm_ = 0.0f;
        }

        // Approximate current from quadratic propeller load plus stall surge.
        const float norm_rpm = rpm_ / std::max(1.0f, params_.rpm_max);
        current_a_ = params_.mechanically_stalled && (pwm_us > params_.pwm_idle_us)
                         ? 18.0f + 0.03f * (pwm_us - params_.pwm_idle_us)
                         : 0.4f + 22.0f * norm_rpm * norm_rpm;

        // Simple first-order thermal rise.
        const float target_temp = params_.ambient_temp_c + 1.4f * current_a_;
        temperature_c_ += (dt_s / 30.0f) * (target_temp - temperature_c_);

        MotorFeedback fb{};
        fb.measured_rpm = rpm_;
        fb.current_a = current_a_;
        fb.temperature_c = temperature_c_;
        fb.last_update_s = now_s;
        fb.valid = true;
        return fb;
    }

    float rpm() const { return rpm_; }
    float current_a() const { return current_a_; }
    float temperature_c() const { return temperature_c_; }

private:
    PlantParams params_{};
    float rpm_ = 0.0f;
    float current_a_ = 0.0f;
    float temperature_c_ = 25.0f;
};

}  // namespace bldc::sim
