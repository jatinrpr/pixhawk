#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "bldc/bldc_controller.hpp"
#include "bldc/pid_controller.hpp"
#include "bldc/throttle_ramp.hpp"
#include "motor_plant.hpp"

namespace {

int g_failures = 0;
int g_passed = 0;

void check(bool condition, const std::string& name) {
    if (condition) {
        ++g_passed;
    } else {
        ++g_failures;
        std::cerr << "[FAIL] " << name << "\n";
    }
}

bool near(float a, float b, float tol) {
    return std::fabs(a - b) <= tol;
}

void test_throttle_ramp_asymmetric() {
    bldc::ThrottleRamp ramp({200.0f, 400.0f}, 1000.0f);

    const float up = ramp.update(1500.0f, 0.5f);
    check(near(up, 1100.0f, 1e-3f), "ThrottleRamp respects acceleration slew limit");

    const float up_clamped = ramp.update(1120.0f, 0.5f);
    check(near(up_clamped, 1120.0f, 1e-3f), "ThrottleRamp reaches target without overshoot");

    const float down = ramp.update(1000.0f, 0.1f);
    check(near(down, 1080.0f, 1e-3f), "ThrottleRamp respects faster deceleration slew limit");

    const float nan_guard = ramp.update(std::numeric_limits<float>::quiet_NaN(), 0.1f);
    check(near(nan_guard, 1080.0f, 1e-3f), "ThrottleRamp ignores NaN target");
}

void test_pid_no_derivative_kick_and_anti_windup() {
    bldc::PidConfig cfg{};
    cfg.kp = 0.1f;
    cfg.ki = 0.5f;
    cfg.kd = 0.05f;
    cfg.output_min = -100.0f;
    cfg.output_max = 100.0f;
    cfg.integral_min = -50.0f;
    cfg.integral_max = 50.0f;
    cfg.derivative_filter_hz = 0.0f;

    bldc::PidController pid(cfg);
    // First sample initializes prev_measurement_; step in setpoint should NOT spike D term.
    const float out1 = pid.update(0.0f, 0.0f, 0.01f, 1100.0f);
    check(near(out1, 1100.0f, 1e-3f), "PID zero error matches feedforward");

    const float out2 = pid.update(500.0f, 0.0f, 0.01f, 1100.0f);
    // Expected: P=50, D=0 (measurement didn't move!), I=0.5*500*0.01=2.5 -> correction=52.5
    check(near(out2 - 1100.0f, 52.5f, 1e-2f), "PID derivative-on-measurement avoids setpoint kick");

    // Drive massive error for 500 ticks and verify anti-windup bounds integral.
    for (int i = 0; i < 500; ++i) {
        (void)pid.update(5000.0f, 0.0f, 0.01f, 1100.0f);
    }
    check(pid.integrator_state() * cfg.ki <= cfg.integral_max + 1e-2f,
          "PID anti-windup clamps integral state");
    check(pid.last_correction() <= cfg.output_max + 1e-2f,
          "PID output correction stays clamped");
}

void test_individual_motor_isolation() {
    bldc::ControllerConfig cfg{};
    cfg.motor_count = 4;
    bldc::BldcController ctrl(cfg);

    bldc::SystemInputs inputs{};
    inputs.vehicle_armed = true;
    inputs.bus_voltage_v = 16.8f;

    bldc::Command cmd{};
    cmd.mode = bldc::ControlMode::IndividualTest;
    cmd.target_motor_id = 1;
    cmd.target_pwm_us.fill(1700.0f);  // Even if other slots filled, only M1 may spin.

    bldc::ControllerStatus st{};
    for (int i = 0; i < 200; ++i) {
        const float t = static_cast<float>(i) * 0.004f;
        inputs.timestamp_s = t;
        cmd.timestamp_s = t;
        st = ctrl.update(cmd, inputs, 0.004f);
    }

    check(st.motors[1].commanded_pwm_us > 1200.0f, "IndividualTest spins selected motor");
    check(near(st.motors[0].commanded_pwm_us, cfg.pwm_disarmed_us, 1e-3f) &&
              near(st.motors[2].commanded_pwm_us, cfg.pwm_disarmed_us, 1e-3f) &&
              near(st.motors[3].commanded_pwm_us, cfg.pwm_disarmed_us, 1e-3f),
          "IndividualTest keeps unselected motors disarmed");
}

void test_multi_motor_mask_and_throttle_ramp_sweep() {
    bldc::ControllerConfig cfg{};
    cfg.motor_count = 4;
    cfg.pwm_ramp = {500.0f, 500.0f};
    bldc::BldcController ctrl(cfg);

    bldc::SystemInputs inputs{};
    inputs.vehicle_armed = true;
    inputs.bus_voltage_v = 16.8f;

    bldc::Command cmd{};
    cmd.mode = bldc::ControlMode::ThrottleRamp;
    cmd.motor_mask = 0x05;  // Motors 0 and 2 only
    cmd.ramp_hold_s = 0.5f;
    cmd.target_pwm_us.fill(1500.0f);

    float max_m0 = 0.0f;
    float max_m1 = 0.0f;
    bldc::ControllerStatus st{};
    for (int i = 0; i < 800; ++i) {
        const float t = static_cast<float>(i) * 0.004f;
        inputs.timestamp_s = t;
        cmd.timestamp_s = t;
        st = ctrl.update(cmd, inputs, 0.004f);
        max_m0 = std::max(max_m0, st.motors[0].commanded_pwm_us);
        max_m1 = std::max(max_m1, st.motors[1].commanded_pwm_us);
    }

    check(near(max_m0, 1500.0f, 1.0f), "ThrottleRamp reaches target peak PWM on masked motors");
    check(near(max_m1, cfg.pwm_disarmed_us, 1e-3f), "ThrottleRamp leaves unmasked motors disarmed");
    check(st.ramp_complete, "ThrottleRamp marks sweep complete");
    check(near(st.motors[0].commanded_pwm_us, cfg.pwm_disarmed_us, 1.0f),
          "ThrottleRamp returns smoothly to disarmed PWM");
}

void test_closed_loop_rpm_regulation_with_disturbance() {
    bldc::ControllerConfig cfg{};
    cfg.motor_count = 4;
    bldc::BldcController ctrl(cfg);
    std::array<bldc::sim::MotorPlant, 4> plants{};

    bldc::SystemInputs inputs{};
    inputs.vehicle_armed = true;
    inputs.bus_voltage_v = 16.8f;

    bldc::Command cmd{};
    cmd.mode = bldc::ControlMode::RpmControl;
    cmd.motor_mask = 0x0F;
    cmd.target_rpm.fill(5000.0f);

    constexpr float kDt = 0.004f;
    for (int i = 0; i < 1000; ++i) {
        const float t = static_cast<float>(i) * kDt;
        inputs.timestamp_s = t;
        cmd.timestamp_s = t;
        if (i == 500) {
            // Sudden voltage sag and load torque disturbance on M0.
            inputs.bus_voltage_v = 15.0f;
            plants[0].set_load_disturbance(800.0f);
        }
        const auto st = ctrl.update(cmd, inputs, kDt);
        for (std::size_t m = 0; m < 4; ++m) {
            inputs.feedback[m] = plants[m].step(st.motors[m].commanded_pwm_us, inputs.bus_voltage_v, kDt, t);
        }
    }

    check(near(inputs.feedback[0].measured_rpm, 5000.0f, 120.0f),
          "Closed-loop PID rejects voltage sag and load disturbance");
    check(near(inputs.feedback[3].measured_rpm, 5000.0f, 80.0f),
          "Closed-loop PID tracks nominal RPM accurately");
}

void test_safety_shutdown_interlocks_and_latch_reset() {
    bldc::ControllerConfig cfg{};
    cfg.motor_count = 4;
    cfg.safety.max_current_a = 30.0f;
    cfg.safety.max_temp_c = 80.0f;
    cfg.safety.min_voltage_v = 13.5f;
    cfg.safety.max_rpm = 9500.0f;
    cfg.safety.cmd_timeout_s = 0.5f;
    cfg.safety.fault_debounce_ticks = 2;
    bldc::BldcController ctrl(cfg);

    // 1. Disarmed interlock blocks output.
    bldc::SystemInputs inputs{};
    inputs.vehicle_armed = false;
    inputs.bus_voltage_v = 16.8f;
    bldc::Command cmd{};
    cmd.mode = bldc::ControlMode::MultiMotorTest;
    cmd.target_pwm_us.fill(1500.0f);
    auto st = ctrl.update(cmd, inputs, 0.004f);
    check(bldc::has_fault(st.system_faults, bldc::kFaultDisarmedInterlock),
          "Disarmed interlock sets fault and blocks output");
    check(near(st.motors[0].commanded_pwm_us, cfg.pwm_disarmed_us, 1e-3f),
          "Disarmed interlock forces safe PWM");

    // 2. Command heartbeat timeout shuts down motors.
    inputs.vehicle_armed = true;
    inputs.timestamp_s = 2.0f;
    cmd.timestamp_s = 1.0f;  // 1.0 s stale > 0.5 s timeout
    st = ctrl.update(cmd, inputs, 0.004f);
    check(bldc::has_fault(st.system_faults, bldc::kFaultCmdTimeout),
          "Command timeout triggers shutdown");

    // 3. Overcurrent latches shutdown even after current returns to normal.
    inputs.timestamp_s = 2.1f;
    cmd.timestamp_s = 2.1f;
    inputs.feedback[0].valid = true;
    inputs.feedback[0].last_update_s = 2.1f;
    inputs.feedback[0].current_a = 45.0f;
    st = ctrl.update(cmd, inputs, 0.004f);
    st = ctrl.update(cmd, inputs, 0.004f);
    check(st.fault_latched && bldc::has_fault(st.motors[0].fault_flags, bldc::kFaultOvercurrent),
          "Debounced overcurrent latches shutdown");

    inputs.feedback[0].current_a = 1.0f;
    st = ctrl.update(cmd, inputs, 0.004f);
    check(st.fault_latched && near(st.motors[0].commanded_pwm_us, cfg.pwm_disarmed_us, 1e-3f),
          "Fault stays latched after condition clears");

    // Reset must fail while armed and actively commanding spin.
    cmd.reset_faults = true;
    st = ctrl.update(cmd, inputs, 0.004f);
    check(st.fault_latched, "Reset refused while armed in active test mode");

    // Reset succeeds when disarmed.
    inputs.vehicle_armed = false;
    cmd.mode = bldc::ControlMode::Disarmed;
    cmd.reset_faults = true;
    st = ctrl.update(cmd, inputs, 0.004f);
    check(!st.fault_latched, "Reset clears latched fault while disarmed");
}

void test_stall_overspeed_overtemp_undervoltage() {
    bldc::ControllerConfig cfg{};
    cfg.safety.fault_debounce_ticks = 1;
    cfg.safety.stall_timeout_s = 0.08f;
    cfg.safety.stall_pwm_threshold_us = 1300.0f;
    cfg.safety.stall_rpm_threshold = 200.0f;
    cfg.pwm_ramp = {5000.0f, 5000.0f};
    bldc::BldcController ctrl(cfg);

    // Overspeed
    bldc::SystemInputs in{};
    in.vehicle_armed = true;
    in.bus_voltage_v = 16.8f;
    in.feedback[2].valid = true;
    in.feedback[2].measured_rpm = 12000.0f;
    bldc::Command cmd{};
    cmd.mode = bldc::ControlMode::MultiMotorTest;
    cmd.target_pwm_us.fill(1500.0f);
    auto st = ctrl.update(cmd, in, 0.01f);
    check(bldc::has_fault(st.motors[2].fault_flags, bldc::kFaultOverspeed), "Overspeed trips shutdown");

    // Overtemp
    ctrl.reset();
    in.feedback[2].measured_rpm = 2000.0f;
    in.feedback[2].temperature_c = 95.0f;
    st = ctrl.update(cmd, in, 0.01f);
    check(bldc::has_fault(st.motors[2].fault_flags, bldc::kFaultOvertemp), "Overtemp trips shutdown");

    // Undervoltage
    ctrl.reset();
    in.feedback[2].temperature_c = 35.0f;
    in.bus_voltage_v = 11.0f;
    st = ctrl.update(cmd, in, 0.01f);
    check(bldc::has_fault(st.system_faults, bldc::kFaultUndervoltage), "Undervoltage trips shutdown");

    // Stall
    ctrl.reset();
    in.bus_voltage_v = 16.8f;
    in.feedback[0].valid = true;
    in.feedback[0].measured_rpm = 0.0f;
    for (int i = 0; i < 20; ++i) {
        st = ctrl.update(cmd, in, 0.01f);
    }
    check(bldc::has_fault(st.motors[0].fault_flags, bldc::kFaultStall), "Stall trips shutdown");
}

}  // namespace

int main() {
    test_throttle_ramp_asymmetric();
    test_pid_no_derivative_kick_and_anti_windup();
    test_individual_motor_isolation();
    test_multi_motor_mask_and_throttle_ramp_sweep();
    test_closed_loop_rpm_regulation_with_disturbance();
    test_safety_shutdown_interlocks_and_latch_reset();
    test_stall_overspeed_overtemp_undervoltage();

    std::cout << "BLDC C++ tests: " << g_passed << " passed, " << g_failures << " failed\n";
    return g_failures == 0 ? 0 : 1;
}
