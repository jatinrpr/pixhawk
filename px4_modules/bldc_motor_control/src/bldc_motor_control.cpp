#include "bldc_motor_control.hpp"

#include <cstdlib>
#include <cstring>

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <uORB/uORB.h>

BldcMotorControl::BldcMotorControl()
    : ModuleParams(nullptr),
      ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default) {
    update_parameters(true);
}

bool BldcMotorControl::init() {
    ScheduleOnInterval(kUpdateIntervalUs);
    PX4_INFO("BLDC motor control started (250 Hz, %d motors)", static_cast<int>(_param_num_motors.get()));
    return true;
}

void BldcMotorControl::update_parameters(bool force) {
    if (!force && !_param_update_sub.updated()) {
        return;
    }

    parameter_update_s pupdate{};
    _param_update_sub.copy(&pupdate);
    ModuleParams::updateParams();

    bldc::ControllerConfig cfg{};
    cfg.motor_count = static_cast<uint8_t>(_param_num_motors.get());
    cfg.pwm_disarmed_us = static_cast<float>(_param_pwm_disarm.get());
    cfg.pwm_idle_us = static_cast<float>(_param_pwm_idle.get());
    cfg.pwm_max_us = static_cast<float>(_param_pwm_max.get());
    cfg.rpm_idle = 1200.0f;
    cfg.rpm_max = _param_rpm_max.get();
    cfg.pwm_ramp.max_rise_per_s = _param_ramp_up.get();
    cfg.pwm_ramp.max_fall_per_s = _param_ramp_down.get();
    cfg.rpm_pid.kp = _param_pid_kp.get();
    cfg.rpm_pid.ki = _param_pid_ki.get();
    cfg.rpm_pid.kd = _param_pid_kd.get();
    cfg.safety.max_rpm = _param_rpm_max.get();
    cfg.safety.max_current_a = _param_curr_max.get();
    cfg.safety.max_temp_c = _param_temp_max.get();
    cfg.safety.min_voltage_v = _param_volt_min.get();
    cfg.safety.cmd_timeout_s = _param_cmd_tout.get();

    _controller.configure(cfg);
}

void BldcMotorControl::Run() {
    if (should_exit()) {
        ScheduleClear();
        bldc::ControllerStatus safe{};
        safe.motor_count = _controller.config().motor_count;
        for (std::size_t i = 0; i < bldc::kMaxMotors; ++i) {
            safe.motors[i].commanded_pwm_us = _controller.config().pwm_disarmed_us;
        }
        publish_actuator_outputs(safe, hrt_absolute_time());
        exit_and_cleanup();
        return;
    }

    const hrt_abstime now_us = hrt_absolute_time();
    const float now_s = static_cast<float>(now_us) * 1e-6f;
    const float dt_s = (_last_run_us > 0)
                           ? math::constrain(static_cast<float>(now_us - _last_run_us) * 1e-6f, 0.001f, 0.05f)
                           : 0.004f;
    _last_run_us = now_us;

    update_parameters(false);

    _inputs.timestamp_s = now_s;

    // 1. Read vehicle arming / safety status.
    vehicle_status_s vs{};
    if (_vehicle_status_sub.update(&vs)) {
        _inputs.vehicle_armed = (vs.arming_state == vehicle_status_s::ARMING_STATE_ARMED) && _param_en.get();
    } else if (!_param_en.get()) {
        _inputs.vehicle_armed = false;
    }

    // 2. Read ESC telemetry (RPM, current, temperature, voltage).
    esc_status_s esc{};
    if (_esc_status_sub.update(&esc)) {
        const std::size_t count = math::min<std::size_t>(esc.esc_count, bldc::kMaxMotors);
        float voltage_sum = 0.0f;
        std::size_t voltage_samples = 0;

        for (std::size_t i = 0; i < count; ++i) {
            _inputs.feedback[i].measured_rpm = static_cast<float>(esc.esc[i].esc_rpm);
            _inputs.feedback[i].current_a = esc.esc[i].esc_current;
            _inputs.feedback[i].temperature_c = esc.esc[i].esc_temperature;
            _inputs.feedback[i].last_update_s = now_s;
            _inputs.feedback[i].valid = true;

            if (esc.esc[i].esc_voltage > 0.0f) {
                voltage_sum += esc.esc[i].esc_voltage;
                ++voltage_samples;
            }
        }

        if (voltage_samples > 0) {
            _inputs.bus_voltage_v = voltage_sum / static_cast<float>(voltage_samples);
            _inputs.voltage_valid = true;
        }
    }

    // 3. Read latest motor test / RPM command topic.
    bldc_motor_command_s msg{};
    if (_cmd_sub.update(&msg)) {
        _active_cmd.mode = static_cast<bldc::ControlMode>(msg.mode);
        _active_cmd.target_motor_id = msg.target_motor_id;
        _active_cmd.motor_mask = msg.motor_mask;
        _active_cmd.ramp_hold_s = msg.ramp_hold_s;
        _active_cmd.reset_faults = msg.reset_faults;
        _active_cmd.timestamp_s = now_s;
        _inputs.kill_switch = msg.kill_switch;

        for (std::size_t i = 0; i < bldc::kMaxMotors; ++i) {
            _active_cmd.target_pwm_us[i] = msg.target_pwm_us[i];
            _active_cmd.target_rpm[i] = msg.target_rpm[i];
        }
    }

    // 4. Execute pure C++ BLDC control & safety monitor.
    const bldc::ControllerStatus st = _controller.update(_active_cmd, _inputs, dt_s);
    _active_cmd.reset_faults = false;  // Consume edge-triggered reset request.

    // 5. Publish PWM outputs and diagnostic telemetry over uORB.
    publish_actuator_outputs(st, now_us);
    publish_motor_status(st, _inputs, now_us);
}

void BldcMotorControl::publish_actuator_outputs(const bldc::ControllerStatus& st, hrt_abstime now_us) {
    actuator_outputs_s out{};
    out.timestamp = now_us;
    out.noutputs = st.motor_count;

    for (std::size_t i = 0; i < bldc::kMaxMotors; ++i) {
        out.output[i] = (i < st.motor_count) ? st.motors[i].commanded_pwm_us : _controller.config().pwm_disarmed_us;
    }

    _actuator_outputs_pub.publish(out);
}

void BldcMotorControl::publish_motor_status(
    const bldc::ControllerStatus& st,
    const bldc::SystemInputs& inputs,
    hrt_abstime now_us) {
    bldc_motor_status_s status_msg{};
    status_msg.timestamp = now_us;
    status_msg.motor_count = st.motor_count;
    status_msg.active_mode = static_cast<uint8_t>(st.active_mode);
    status_msg.armed = st.armed;
    status_msg.fault_latched = st.fault_latched;
    status_msg.bus_voltage_v = st.bus_voltage_v;

    for (std::size_t i = 0; i < bldc::kMaxMotors; ++i) {
        status_msg.fault_flags[i] = st.motors[i].fault_flags;
        status_msg.target_rpm[i] = st.motors[i].ramped_target_rpm;
        status_msg.measured_rpm[i] = st.motors[i].measured_rpm;
        status_msg.commanded_pwm_us[i] = st.motors[i].commanded_pwm_us;
        status_msg.current_a[i] = inputs.feedback[i].current_a;
        status_msg.temperature_c[i] = inputs.feedback[i].temperature_c;
    }

    _motor_status_pub.publish(status_msg);
}

void BldcMotorControl::publish_cli_command(const bldc_motor_command_s& cmd) {
    uORB::Publication<bldc_motor_command_s> pub{ORB_ID(bldc_motor_command)};
    pub.publish(cmd);
}

int BldcMotorControl::print_status() {
    const bldc::ControllerStatus& st = _controller.status();
    PX4_INFO("Mode: %s | Armed: %d | Fault latched: %d | Bus: %.2f V",
             bldc::mode_to_string(st.active_mode),
             st.armed ? 1 : 0,
             st.fault_latched ? 1 : 0,
             static_cast<double>(st.bus_voltage_v));

    for (uint8_t i = 0; i < st.motor_count; ++i) {
        const auto& m = st.motors[i];
        PX4_INFO("  M%u | PWM: %.1f us | Target: %.0f RPM | Meas: %.0f RPM | Fault: %s",
                 static_cast<unsigned>(i),
                 static_cast<double>(m.commanded_pwm_us),
                 static_cast<double>(m.ramped_target_rpm),
                 static_cast<double>(m.measured_rpm),
                 bldc::first_fault_to_string(m.fault_flags));
    }
    return 0;
}

int BldcMotorControl::task_spawn(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

    BldcMotorControl* instance = new BldcMotorControl();
    if (!instance) {
        PX4_ERR("alloc failed");
        return PX4_ERROR;
    }

    _object.store(instance);
    _task_id = task_id_is_work_queue;

    if (instance->init()) {
        return PX4_OK;
    }

    delete instance;
    _object.store(nullptr);
    _task_id = -1;
    return PX4_ERROR;
}

int BldcMotorControl::custom_command(int argc, char* argv[]) {
    if (argc < 1) {
        return print_usage("missing command");
    }

    bldc_motor_command_s cmd{};
    cmd.timestamp = hrt_absolute_time();

    const char* subcmd = argv[0];
    if (std::strcmp(subcmd, "test") == 0 && argc >= 3) {
        cmd.mode = bldc_motor_command_s::MODE_INDIVIDUAL_TEST;
        cmd.target_motor_id = static_cast<uint8_t>(std::atoi(argv[1]));
        const float pwm_us = static_cast<float>(std::atof(argv[2]));
        if (cmd.target_motor_id < bldc::kMaxMotors) {
            cmd.target_pwm_us[cmd.target_motor_id] = pwm_us;
        }
        publish_cli_command(cmd);
        PX4_INFO("Individual test -> M%u at %.0f us", static_cast<unsigned>(cmd.target_motor_id),
                 static_cast<double>(pwm_us));
        return PX4_OK;
    }

    if (std::strcmp(subcmd, "test-all") == 0 && argc >= 2) {
        cmd.mode = bldc_motor_command_s::MODE_MULTI_TEST;
        cmd.motor_mask = (argc >= 3) ? static_cast<uint8_t>(std::strtoul(argv[2], nullptr, 0)) : 0x0F;
        const float pwm_us = static_cast<float>(std::atof(argv[1]));
        for (float& v : cmd.target_pwm_us) {
            v = pwm_us;
        }
        publish_cli_command(cmd);
        PX4_INFO("Multi-motor test -> mask=0x%02x at %.0f us", static_cast<unsigned>(cmd.motor_mask),
                 static_cast<double>(pwm_us));
        return PX4_OK;
    }

    if (std::strcmp(subcmd, "ramp") == 0 && argc >= 3) {
        cmd.mode = bldc_motor_command_s::MODE_THROTTLE_RAMP;
        cmd.motor_mask = 0x0F;
        const float peak_pwm_us = static_cast<float>(std::atof(argv[1]));
        cmd.ramp_hold_s = static_cast<float>(std::atof(argv[2]));
        for (float& v : cmd.target_pwm_us) {
            v = peak_pwm_us;
        }
        publish_cli_command(cmd);
        PX4_INFO("Throttle ramp -> peak %.0f us, hold %.1f s", static_cast<double>(peak_pwm_us),
                 static_cast<double>(cmd.ramp_hold_s));
        return PX4_OK;
    }

    if (std::strcmp(subcmd, "rpm") == 0 && argc >= 2) {
        cmd.mode = bldc_motor_command_s::MODE_RPM_CONTROL;
        cmd.motor_mask = 0x0F;
        const float rpm = static_cast<float>(std::atof(argv[1]));
        for (float& v : cmd.target_rpm) {
            v = rpm;
        }
        publish_cli_command(cmd);
        PX4_INFO("Closed-loop RPM -> %.0f RPM", static_cast<double>(rpm));
        return PX4_OK;
    }

    if (std::strcmp(subcmd, "kill") == 0) {
        cmd.mode = bldc_motor_command_s::MODE_EMERGENCY_STOP;
        cmd.kill_switch = true;
        publish_cli_command(cmd);
        PX4_WARN("Emergency stop published!");
        return PX4_OK;
    }

    if (std::strcmp(subcmd, "reset") == 0) {
        cmd.mode = bldc_motor_command_s::MODE_DISARMED;
        cmd.reset_faults = true;
        publish_cli_command(cmd);
        PX4_INFO("Fault reset requested (requires disarmed state)");
        return PX4_OK;
    }

    return print_usage("unknown command");
}

int BldcMotorControl::print_usage(const char* reason) {
    if (reason) {
        PX4_WARN("%s\n", reason);
    }

    PRINT_MODULE_DESCRIPTION(
        R"DESCR_STR(
### Description
BLDC motor control module using uORB for PWM-based ESC actuation.
Supports individual and multi-motor bench tests, asymmetric throttle ramps,
closed-loop PID RPM regulation, and latched automatic safety shutdown.
)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("bldc_motor_control", "controller");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_COMMAND_DESCR("test <motor_id> <pwm_us>", "Spin one motor while keeping others disarmed");
    PRINT_MODULE_USAGE_COMMAND_DESCR("test-all <pwm_us> [mask]", "Synchronized multi-motor PWM test");
    PRINT_MODULE_USAGE_COMMAND_DESCR("ramp <peak_pwm_us> <hold_s>", "Execute throttle ramp-up, hold, and ramp-down");
    PRINT_MODULE_USAGE_COMMAND_DESCR("rpm <target_rpm>", "Enable closed-loop PID RPM regulation");
    PRINT_MODULE_USAGE_COMMAND_DESCR("kill", "Trigger immediate shutdown and latch fault");
    PRINT_MODULE_USAGE_COMMAND_DESCR("reset", "Clear latched safety faults while disarmed");
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
    return 0;
}

extern "C" __EXPORT int bldc_motor_control_main(int argc, char* argv[]) {
    return BldcMotorControl::main(argc, argv);
}
