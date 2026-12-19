#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "bldc/types.hpp"

namespace bldc {

struct SafetyReport {
    bool shutdown_required = false;
    bool fault_latched = false;
    uint32_t system_faults = kFaultNone;
    std::array<uint32_t, kMaxMotors> motor_faults{};
};

/**
 * Evaluates hard safety constraints across all configured motors and latches
 * shutdown faults until an explicit reset is requested under safe conditions.
 */
class SafetyMonitor {
public:
    SafetyMonitor() = default;
    explicit SafetyMonitor(const SafetyConfig& config);

    void configure(const SafetyConfig& config);
    void reset_all();
    bool try_reset_latched(const SystemInputs& inputs, const Command& cmd);

    SafetyReport evaluate(
        uint8_t motor_count,
        const SystemInputs& inputs,
        const Command& cmd,
        const std::array<float, kMaxMotors>& prev_pwm_us,
        const std::array<bool, kMaxMotors>& motor_active,
        float dt_s);

    bool is_latched() const { return fault_latched_; }

private:
    static bool update_debounce(uint32_t& counter, bool condition, uint32_t threshold);

    SafetyConfig config_{};
    bool fault_latched_ = false;
    uint32_t latched_system_faults_ = kFaultNone;
    std::array<uint32_t, kMaxMotors> latched_motor_faults_{};

    std::array<uint32_t, kMaxMotors> overspeed_ticks_{};
    std::array<uint32_t, kMaxMotors> overcurrent_ticks_{};
    std::array<uint32_t, kMaxMotors> overtemp_ticks_{};
    std::array<float, kMaxMotors> stall_timer_s_{};
    uint32_t undervoltage_ticks_ = 0;
};

}  // namespace bldc
