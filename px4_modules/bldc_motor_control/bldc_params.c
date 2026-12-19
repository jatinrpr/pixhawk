/**
 * @file bldc_params.c
 * PX4 parameter definitions for the BLDC motor control module.
 */

/**
 * Enable BLDC motor control module outputs
 *
 * @boolean
 * @group BLDC Motor Control
 */
PARAM_DEFINE_INT32(BLDC_EN, 0);

/**
 * Number of active BLDC motors (1 to 8)
 *
 * @min 1
 * @max 8
 * @group BLDC Motor Control
 */
PARAM_DEFINE_INT32(BLDC_NUM_MOTORS, 4);

/**
 * Disarmed safe PWM pulse width
 *
 * @unit us
 * @min 800
 * @max 1200
 * @group BLDC Motor Control
 */
PARAM_DEFINE_INT32(BLDC_PWM_DISARM, 1000);

/**
 * Armed idle PWM pulse width
 *
 * @unit us
 * @min 900
 * @max 1400
 * @group BLDC Motor Control
 */
PARAM_DEFINE_INT32(BLDC_PWM_IDLE, 1100);

/**
 * Maximum allowed PWM pulse width
 *
 * @unit us
 * @min 1200
 * @max 2200
 * @group BLDC Motor Control
 */
PARAM_DEFINE_INT32(BLDC_PWM_MAX, 1950);

/**
 * Maximum allowed motor RPM before overspeed trip
 *
 * @unit rpm
 * @min 500
 * @max 30000
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_RPM_MAX, 10000.0f);

/**
 * Throttle ramp-up slew rate
 *
 * @unit us/s
 * @min 20.0
 * @max 2000.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_RAMP_UP, 300.0f);

/**
 * Throttle ramp-down slew rate
 *
 * @unit us/s
 * @min 20.0
 * @max 4000.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_RAMP_DOWN, 500.0f);

/**
 * RPM PID proportional gain (us per RPM error)
 *
 * @min 0.0
 * @max 2.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_PID_KP, 0.08f);

/**
 * RPM PID integral gain (us per RPM*s error)
 *
 * @min 0.0
 * @max 2.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_PID_KI, 0.12f);

/**
 * RPM PID derivative gain (us per RPM/s)
 *
 * @min 0.0
 * @max 0.5
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_PID_KD, 0.002f);

/**
 * Maximum per-motor current before automatic shutdown
 *
 * @unit A
 * @min 1.0
 * @max 150.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_CURR_MAX, 35.0f);

/**
 * Maximum ESC/motor temperature before thermal shutdown
 *
 * @unit C
 * @min 40.0
 * @max 130.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_TEMP_MAX, 85.0f);

/**
 * Minimum bus voltage before undervoltage shutdown
 *
 * @unit V
 * @min 6.0
 * @max 60.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_VOLT_MIN, 13.2f);

/**
 * Command heartbeat timeout before automatic ramp-down/shutdown
 *
 * @unit s
 * @min 0.1
 * @max 10.0
 * @group BLDC Motor Control
 */
PARAM_DEFINE_FLOAT(BLDC_CMD_TOUT, 1.0f);
