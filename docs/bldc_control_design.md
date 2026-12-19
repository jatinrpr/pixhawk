# BLDC Motor Control Module Design

This document details the control algorithms, architecture, and safety interlocks implemented in `px4_modules/bldc_motor_control/`.

## 1. Layered Design (Pure Core + PX4 Wrapper)

To keep embedded logic testable off-target without a NuttX toolchain, the module is split into two layers:

1. **Pure C++17 Control Core (`namespace bldc`, zero heap allocation, zero OS dependencies)**
   - `pid_controller.{hpp,cpp}` — RPM speed regulator with feedforward, anti-windup, and filtered derivative on measurement
   - `throttle_ramp.{hpp,cpp}` — Asymmetric slew-rate limiter (separate acceleration & deceleration slopes)
   - `safety_monitor.{hpp,cpp}` — Per-motor and system-wide limit enforcement, watchdogs, stall detection, and latched shutdown faults
   - `bldc_controller.{hpp,cpp}` — Multi-motor coordinator managing idle/individual-test/multi-motor-test/ramp/RPM-control modes and PWM mapping
2. **PX4 Integration Wrapper (`src/bldc_motor_control.{hpp,cpp}`, `bldc_params.c`, `msg/*.msg`)**
   - `ModuleBase<BldcMotorControl>` CLI (`start`, `stop`, `status`, `test`, `test-all`, `ramp`, `kill`, `reset`)
   - `px4::ScheduledWorkItem` running at 250 Hz (`dt = 4 ms`)
   - `uORB` subscriptions (`bldc_motor_command`, `esc_status`, `vehicle_status`, `parameter_update`)
   - `uORB` publications (`actuator_outputs`, `bldc_motor_status`)

## 2. Control Loop Structure

For each enabled motor $i \in \{0, \dots, N-1\}$:

```mermaid
flowchart LR
    SP["Target RPM\nor Target PWM"] --> RAMP["ThrottleRamp\n(Accel / Decel Slew Limit)"]
    RAMP --> MODE{"Control Mode"}
    MODE -->|"Open-Loop PWM"| CLAMP["Clamp & Disarmed\nSafe Output"]
    MODE -->|"Closed-Loop RPM"| FF["Feedforward\nRPM -> PWM"]
    MODE -->|"Closed-Loop RPM"| PID["PidController\n(P + I w/ anti-windup\n+ filtered D on meas)"]
    FF --> SUM(("+"))
    PID --> SUM
    SUM --> CLAMP
    SAFE["SafetyMonitor\n(Interlocks & Fault Latch)"] -->|"OK / TRIP"| CLAMP
    CLAMP --> PWM["PWM Out (1000-2000 us)\n-> uORB actuator_outputs"]
    ESC["ESC Feedback\n(RPM, A, C, V)"] --> PID
    ESC --> SAFE
```

### Throttle Ramp (Slew-Rate Limiter)
Instant step changes in BLDC throttle cause high inrush current spikes, bus voltage sag, and propeller torque shock. The asymmetric ramp bounds the commanded rate:

- Increasing command (acceleration): $\Delta y \le r_{\text{up}} \cdot \Delta t$
- Decreasing command (deceleration): $\Delta y \ge -r_{\text{down}} \cdot \Delta t$
- Emergency shutdown / fault trip: bypasses deceleration ramp and drives immediately to `pwm_disarmed` (`1000 µs` or configured safe pulse).

### Closed-Loop RPM Regulation (PID + Feedforward)
When operating in `RPM_REGULATION` mode:

$$
u_{\text{pwm}} = u_{\text{ff}}(\omega_{\text{ref}}) + K_p e + K_i \int e \, dt - K_d \frac{d \omega_{\text{filt}}}{dt}
$$

Key implementation details:
- **Linear feedforward** maps target RPM linearly between `[rpm_idle, rpm_max]` to `[pwm_idle, pwm_max]`, letting the PID loop focus on disturbance rejection (voltage sag, gust load, prop variance) rather than carrying the entire steady-state duty cycle.
- **Derivative on measurement** eliminates derivative kick when the RPM setpoint jumps.
- **First-order low-pass filter** on the derivative term attenuates tachometer / ESC eRPM quantization noise (`derivative_filter_hz`).
- **Conditional integration anti-windup**: integration is paused whenever the output is saturated in the same direction as the error, preventing overshoot after transients or stalls.

## 3. Supported Test Modes

| Mode | Purpose | Motor Mask |
| :--- | :--- | :--- |
| `DISARMED` | Safe idle output (`pwm_disarmed`), integrators reset | All |
| `INDIVIDUAL_TEST` | Bench spin check on one motor (`motor_id`, PWM or RPM) while all others remain at `pwm_disarmed` | Single bit |
| `MULTI_MOTOR_TEST` | Synchronized step or target test on a bitmask (e.g. `0x0F` for quadcopter motors 0–3) | Bitmask |
| `THROTTLE_RAMP` | Automated ramp-up, hold, and ramp-down sweep for thrust-stand characterization | Bitmask |
| `RPM_CONTROL` | Closed-loop PID RPM tracking with per-motor setpoint array | Per-motor |
| `EMERGENCY_STOP` | Immediate cutoff to `pwm_disarmed`, fault latched until explicit `reset` | All |

## 4. Safety State Machine & Automatic Shutdown

Every control tick checks the following conditions **before** issuing PWM outputs:

| Fault Flag | Trigger Condition | Action |
| :--- | :--- | :--- |
| `KILL_SWITCH` | Hardware/software kill asserted or `vehicle_status.armed == false` while spinning | Immediate cutoff, latch until cleared + reset |
| `CMD_TIMEOUT` | No valid command received within `cmd_timeout_s` | Auto-shutdown to `pwm_disarmed` |
| `FEEDBACK_TIMEOUT` | ESC/RPM telemetry stale beyond `telemetry_timeout_s` in RPM mode | Immediate cutoff |
| `OVERSPEED` | Measured RPM exceeds `max_rpm` for `fault_debounce_ticks` | Immediate cutoff, latched |
| `OVERCURRENT` | Phase/bus current exceeds `max_current_a` for `fault_debounce_ticks` | Immediate cutoff, latched |
| `OVERTEMP` | ESC/motor temperature exceeds `max_temp_c` | Immediate cutoff, latched |
| `UNDERVOLTAGE` | Bus voltage drops below `min_voltage_v` for `fault_debounce_ticks` | Immediate cutoff, latched |
| `STALL` | High command (`>= stall_pwm_threshold`) with RPM `< stall_rpm_threshold` beyond `stall_timeout_s` | Immediate cutoff, latched |

Faults are **latched**: clearing the physical condition alone will **not** restart the motors. An operator must explicitly issue `reset` after ensuring the fault cause is gone and the system is disarmed or commanded back to zero.

> **Bench Safety Warning**: Always remove propellers during individual/multi-motor bench testing and confirm `BLDC_PWM_MIN`/`BLDC_PWM_DISARM` match your ESC calibration before arming.
