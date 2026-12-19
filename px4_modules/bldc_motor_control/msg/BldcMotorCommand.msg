# Command topic for PX4 BLDC motor control & bench testing module

uint64 timestamp                        # time since system start (microseconds)

uint8 MODE_DISARMED        = 0
uint8 MODE_INDIVIDUAL_TEST = 1          # test single motor selected by target_motor_id
uint8 MODE_MULTI_TEST      = 2          # synchronized test using motor_mask
uint8 MODE_THROTTLE_RAMP   = 3          # automated ramp-up, hold, ramp-down sweep
uint8 MODE_RPM_CONTROL     = 4          # closed-loop PID RPM regulation
uint8 MODE_EMERGENCY_STOP  = 5          # immediate PWM cutoff and fault latch

uint8 mode
uint8 target_motor_id                   # 0..7 for MODE_INDIVIDUAL_TEST
uint8 motor_mask                        # bitmask of active motors (bit i = motor i)
bool kill_switch                        # immediate emergency cutoff when true
bool reset_faults                       # clear latched safety faults when safe

float32[8] target_pwm_us                # open-loop target PWM per motor (1000..2000 us)
float32[8] target_rpm                   # closed-loop target RPM per motor
float32 ramp_hold_s                     # hold duration for MODE_THROTTLE_RAMP
