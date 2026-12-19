#include <array>
#include <iomanip>
#include <iostream>

#include "bldc/bldc_controller.hpp"
#include "motor_plant.hpp"

int main() {
    using namespace bldc;

    ControllerConfig cfg{};
    cfg.motor_count = 4;
    BldcController controller(cfg);

    std::array<sim::MotorPlant, 4> plants{};
    SystemInputs inputs{};
    inputs.bus_voltage_v = 16.8f;
    inputs.voltage_valid = true;
    inputs.vehicle_armed = true;

    constexpr float kDt = 0.004f;  // 250 Hz matching PX4 ScheduledWorkItem
    float t = 0.0f;

    auto step_all = [&](Command& cmd) {
        cmd.timestamp_s = t;
        inputs.timestamp_s = t;
        const ControllerStatus st = controller.update(cmd, inputs, kDt);
        for (std::size_t i = 0; i < 4; ++i) {
            inputs.feedback[i] = plants[i].step(st.motors[i].commanded_pwm_us, inputs.bus_voltage_v, kDt, t);
        }
        t += kDt;
        return st;
    };

    std::cout << std::fixed << std::setprecision(1);
    std::cout << "=== Pixhawk BLDC Motor Control Bench Simulation (250 Hz) ===\n\n";

    // Phase 1: Individual motor bench test (Motor 2 only @ 1450 us)
    Command cmd{};
    cmd.mode = ControlMode::IndividualTest;
    cmd.target_motor_id = 2;
    cmd.target_pwm_us[2] = 1450.0f;
    ControllerStatus st{};
    for (int k = 0; k < 500; ++k) {
        st = step_all(cmd);
    }
    std::cout << "[1] Individual Test (M2=1450 us, others disarmed)\n";
    for (std::size_t i = 0; i < 4; ++i) {
        std::cout << "    M" << i << ": PWM=" << st.motors[i].commanded_pwm_us
                  << " us, RPM=" << inputs.feedback[i].measured_rpm << "\n";
    }

    // Phase 2: Multi-motor throttle ramp sweep (all 4 motors -> 1600 us, hold 1.0 s)
    cmd = Command{};
    cmd.mode = ControlMode::ThrottleRamp;
    cmd.motor_mask = 0x0F;
    cmd.ramp_hold_s = 1.0f;
    cmd.target_pwm_us.fill(1600.0f);
    float peak_pwm = 0.0f;
    while (!st.ramp_complete && t < 12.0f) {
        st = step_all(cmd);
        peak_pwm = std::max(peak_pwm, st.motors[0].commanded_pwm_us);
    }
    std::cout << "\n[2] Multi-Motor Throttle Ramp Sweep\n"
              << "    Peak PWM=" << peak_pwm << " us, End PWM=" << st.motors[0].commanded_pwm_us
              << " us, Ramp complete=" << (st.ramp_complete ? "yes" : "no") << "\n";

    // Phase 3: Closed-loop PID RPM regulation with load disturbance & voltage sag
    cmd = Command{};
    cmd.mode = ControlMode::RpmControl;
    cmd.motor_mask = 0x0F;
    cmd.target_rpm.fill(5500.0f);
    for (int k = 0; k < 750; ++k) {
        st = step_all(cmd);
    }
    const float steady_rpm = inputs.feedback[0].measured_rpm;

    // Apply gust disturbance + battery sag
    inputs.bus_voltage_v = 15.2f;
    plants[0].set_load_disturbance(700.0f);
    for (int k = 0; k < 750; ++k) {
        st = step_all(cmd);
    }
    const float disturbed_rpm = inputs.feedback[0].measured_rpm;
    std::cout << "\n[3] Closed-Loop PID RPM Regulation (Target 5500 RPM)\n"
              << "    Steady RPM (16.8 V)=" << steady_rpm
              << ", Recovered RPM (15.2 V + 700 RPM load)=" << disturbed_rpm
              << ", M0 PWM=" << st.motors[0].commanded_pwm_us << " us\n";

    // Phase 4: Simulated rotor stall triggering automatic latched shutdown
    plants[1].set_stalled(true);
    for (int k = 0; k < 400; ++k) {
        st = step_all(cmd);
        if (st.fault_latched) {
            break;
        }
    }
    std::cout << "\n[4] Fault Injection (M1 mechanical stall)\n"
              << "    Fault latched=" << (st.fault_latched ? "yes" : "no")
              << ", M1 fault=" << first_fault_to_string(st.motors[1].fault_flags)
              << ", Shutdown PWM=" << st.motors[0].commanded_pwm_us << " us\n";

    return st.fault_latched ? 0 : 1;
}
