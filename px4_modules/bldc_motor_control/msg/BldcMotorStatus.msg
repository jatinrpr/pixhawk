# Telemetry and fault status published by bldc_motor_control

uint64 timestamp                        # time since system start (microseconds)

uint8 motor_count                       # configured number of active motors
uint8 active_mode                       # matches BldcMotorCommand::MODE_*
bool armed                              # true when module outputs are live
bool fault_latched                      # true if any safety fault latched shutdown

uint32[8] fault_flags                   # per-motor FaultFlag bitmask
float32[8] target_rpm                   # ramped target RPM per motor
float32[8] measured_rpm                 # latest measured RPM from ESC/tach feedback
float32[8] commanded_pwm_us             # final PWM command published to actuator_outputs
float32[8] current_a                    # latest motor current reading (A)
float32[8] temperature_c                # latest motor/ESC temperature reading (C)
float32 bus_voltage_v                   # latest DC bus voltage reading (V)
