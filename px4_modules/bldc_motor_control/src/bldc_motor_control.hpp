#pragma once

#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/bldc_motor_command.h>
#include <uORB/topics/bldc_motor_status.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_status.h>

#include "bldc/bldc_controller.hpp"

using namespace time_literals;

class BldcMotorControl : public ModuleBase<BldcMotorControl>,
                         public ModuleParams,
                         public px4::ScheduledWorkItem {
public:
    BldcMotorControl();
    ~BldcMotorControl() override = default;

    /** @see ModuleBase */
    static int task_spawn(int argc, char* argv[]);

    /** @see ModuleBase */
    static int custom_command(int argc, char* argv[]);

    /** @see ModuleBase */
    static int print_usage(const char* reason = nullptr);

    bool init();

    int print_status() override;

private:
    void Run() override;
    void update_parameters(bool force = false);
    void publish_actuator_outputs(const bldc::ControllerStatus& st, hrt_abstime now_us);
    void publish_motor_status(const bldc::ControllerStatus& st, const bldc::SystemInputs& inputs, hrt_abstime now_us);
    static void publish_cli_command(const bldc_motor_command_s& cmd);

    static constexpr uint32_t kUpdateIntervalUs = 4000;  // 250 Hz

    bldc::BldcController _controller{};
    bldc::Command _active_cmd{};
    bldc::SystemInputs _inputs{};
    hrt_abstime _last_run_us{0};

    // uORB Subscriptions
    uORB::Subscription _cmd_sub{ORB_ID(bldc_motor_command)};
    uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
    uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
    uORB::SubscriptionInterval _param_update_sub{ORB_ID(parameter_update), 1_s};

    // uORB Publications
    uORB::Publication<actuator_outputs_s> _actuator_outputs_pub{ORB_ID(actuator_outputs)};
    uORB::Publication<bldc_motor_status_s> _motor_status_pub{ORB_ID(bldc_motor_status)};

    DEFINE_PARAMETERS(
        (ParamInt<px4::params::BLDC_EN>) _param_en,
        (ParamInt<px4::params::BLDC_NUM_MOTORS>) _param_num_motors,
        (ParamInt<px4::params::BLDC_PWM_DISARM>) _param_pwm_disarm,
        (ParamInt<px4::params::BLDC_PWM_IDLE>) _param_pwm_idle,
        (ParamInt<px4::params::BLDC_PWM_MAX>) _param_pwm_max,
        (ParamFloat<px4::params::BLDC_RPM_MAX>) _param_rpm_max,
        (ParamFloat<px4::params::BLDC_RAMP_UP>) _param_ramp_up,
        (ParamFloat<px4::params::BLDC_RAMP_DOWN>) _param_ramp_down,
        (ParamFloat<px4::params::BLDC_PID_KP>) _param_pid_kp,
        (ParamFloat<px4::params::BLDC_PID_KI>) _param_pid_ki,
        (ParamFloat<px4::params::BLDC_PID_KD>) _param_pid_kd,
        (ParamFloat<px4::params::BLDC_CURR_MAX>) _param_curr_max,
        (ParamFloat<px4::params::BLDC_TEMP_MAX>) _param_temp_max,
        (ParamFloat<px4::params::BLDC_VOLT_MIN>) _param_volt_min,
        (ParamFloat<px4::params::BLDC_CMD_TOUT>) _param_cmd_tout
    )
};
