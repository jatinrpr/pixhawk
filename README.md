# Pixhawk Flight Controller for Flying EVs

**Timeline:** January 2026 – May 2026 (Team Project)  
**Stack:** PX4 · C++17 · Python · MAVSDK · STM32 · uORB

Architecture study, autonomous MAVSDK offboard navigation software, and a PX4 BLDC motor control module developed for Flying EV propulsion and flight-controller validation.

---

## Repository Structure

```text
.
├── docs/
│   ├── pixhawk_architecture.md        # Dual-MCU STM32 FMU/IO study, I2C/SPI protocols, PX4 uORB
│   ├── bldc_control_design.md         # Throttle ramp, PID + feedforward RPM control, safety state machine
│   └── navigation_protocol.md         # NED frame, square trajectory state machine, offboard lifecycle
├── stm32_study/
│   ├── bus_register_notes.md          # SPI/I2C bring-up checklists, bus speeds, PWM ESC timing
│   └── sensor_config_reference.hpp    # Reference STM32 SPI/I2C sensor descriptor table (compile-time checked)
├── navigation/                        # Python MAVSDK autonomous square-trajectory controller
│   ├── config.py                      # MissionConfig dataclass, validation, JSON loader
│   ├── trajectory.py                  # Closed-loop NED square velocity planner & yaw modes
│   ├── telemetry.py                   # CSV telemetry recorder & cross-track/altitude error metrics
│   ├── mock_drone.py                  # Deterministic kinematic mock for offline dry runs & tests
│   ├── mavsdk_adapter.py              # Live MAVSDK adapter for PX4 SITL / Pixhawk hardware
│   ├── square_mission.py              # CLI entry point (`python -m navigation.square_mission`)
│   ├── requirements.txt
│   ├── pyproject.toml
│   └── tests/
│       └── test_square_mission.py     # Unit & end-to-end simulation tests (unittest / pytest compatible)
├── px4_modules/
│   └── bldc_motor_control/            # PX4 C++ BLDC motor control module + testable pure core
│       ├── CMakeLists.txt             # PX4 `px4_add_module(...)` definition
│       ├── Kconfig                    # `MODULES_BLDC_MOTOR_CONTROL` menu entry
│       ├── bldc_params.c              # PX4 parameter definitions (`BLDC_*`)
│       ├── msg/
│       │   ├── BldcMotorCommand.msg   # Custom uORB command topic
│       │   └── BldcMotorStatus.msg    # Custom uORB telemetry & fault bitmask topic
│       ├── include/bldc/              # Pure C++17 headers (no OS / heap dependencies)
│       │   ├── types.hpp
│       │   ├── pid_controller.hpp
│       │   ├── throttle_ramp.hpp
│       │   ├── safety_monitor.hpp
│       │   └── bldc_controller.hpp
│       ├── src/
│       │   ├── pid_controller.cpp     # Anti-windup PID w/ filtered derivative on measurement
│       │   ├── throttle_ramp.cpp      # Asymmetric accel/decel slew-rate limiter
│       │   ├── safety_monitor.cpp     # Interlocks, watchdogs, stall & thermal/current trips
│       │   ├── bldc_controller.cpp    # Multi-motor coordinator & PWM mapping
│       │   ├── bldc_motor_control.hpp # PX4 ModuleBase + ScheduledWorkItem + uORB wrapper
│       │   └── bldc_motor_control.cpp # 250 Hz loop + CLI (`test`, `test-all`, `ramp`, `rpm`, `kill`, `reset`)
│       ├── sim/
│       │   ├── motor_plant.hpp        # First-order BLDC electro-mechanical plant model
│       │   └── demo_bench_test.cpp    # Standalone bench simulation driver
│       └── tests/
│           └── test_bldc_control.cpp  # Standalone C++17 unit tests
├── .github/workflows/ci.yml           # Automated C++ (CMake/CTest) and Python CI checks
├── CMakeLists.txt                     # Standalone C++17 build & CTest configuration
├── Makefile                           # Convenience targets for g++ / make environments
└── LICENSE                            # MIT
```

---

## System Overview

```mermaid
flowchart LR
    NAV["Python MAVSDK\nSquare Trajectory\n(offboard velocity NED)"] -->|"MAVLink / UDP / Serial"| PX4["PX4 Middleware (uORB)"]
    CMD["CLI / Bench Command\n(BldcMotorCommand)"] -->|"uORB pub/sub"| MOD["bldc_motor_control\n(250 Hz ScheduledWorkItem)"]
    ESC["ESC Feedback\n(esc_status)"] -->|"RPM, A, C, V"| MOD
    VS["Commander\n(vehicle_status)"] -->|"Armed State"| MOD
    PX4 <--> VS
    MOD -->|"actuator_outputs (PWM us)"| OUT["Timer PWM Outputs\n(STM32 FMU / IO)"]
    MOD -->|"BldcMotorStatus"| LOG["SD Logger / Telemetry"]
```

---

## Highlights by Workstream

### 1. Pixhawk & STM32 Architecture Study
- Documented FMU (`STM32F7` / `STM32H7`) vs. I/O coprocessor (`STM32F1` / `STM32F3`) partitioning, SPI DMA vs. I2C bus trade-offs, pull-up/recovery checklists, and PX4 `uORB` work-queue scheduling in [`docs/pixhawk_architecture.md`](docs/pixhawk_architecture.md) and [`stm32_study/bus_register_notes.md`](stm32_study/bus_register_notes.md).
- Included a compile-time validated C++ reference descriptor table for typical Pixhawk sensors (`ICM-42688-P`, `BMI088`, `MS5611`, `IST8310`, `BMP388`) in [`stm32_study/sensor_config_reference.hpp`](stm32_study/sensor_config_reference.hpp).

### 2. Autonomous Square Trajectory Navigation (Python + MAVSDK)
- Executes predefined square trajectories in the local **NED** frame using MAVSDK offboard velocity control (`VelocityNedYaw`) at `>= 4 Hz` (default `10 Hz`).
- Features smooth corner deceleration, proportional cross-track & altitude hold, configurable yaw modes (`follow_path`, `fixed_north`, `fixed_custom`), pre-flight health/battery gates, setpoint priming before `offboard.start()`, graceful `SIGINT`/`SIGTERM` abort handling with RTL/Land, and CSV telemetry export with tracking error metrics.
- Decoupled behind a `DroneAdapter` protocol so offline `--dry-run` simulation and unit tests run with pure Python stdlib while live flight/SITL uses `mavsdk`.

### 3. PX4 C++ BLDC Motor Control Module (`uORB`)
- Clean separation between the **zero-heap, OS-independent C++17 core** (`namespace bldc`) and the **PX4 wrapper** (`ModuleBase` + `ScheduledWorkItem` at 250 Hz publishing `actuator_outputs` and `BldcMotorStatus`).
- Supports:
  - **Individual motor testing** (`test <motor_id> <pwm_us>`) — isolates one motor and keeps all others at `pwm_disarmed_us`
  - **Multi-motor testing** (`test-all <pwm_us> [mask]`) — synchronized spin across a bitmask
  - **Throttle ramp sweeps** (`ramp <peak_pwm_us> <hold_s>`) — asymmetric acceleration/deceleration slew limiter
  - **Closed-loop PID RPM regulation** (`rpm <target_rpm>`) — linear RPM-to-PWM feedforward, derivative on measurement with low-pass filtering, and conditional integration anti-windup
  - **Safety constraints & automatic shutdown** — disarm interlock, kill switch / emergency stop, command & telemetry watchdogs, debounced overspeed/overcurrent/overtemp/undervoltage trips, and stall detection with latched faults requiring an explicit disarmed `reset`.

---

## Quick Start

### Python Navigation (Offline Dry Run)

No external packages or simulator required:

```bash
python -m unittest discover -s navigation/tests -v
python -m navigation.square_mission --dry-run --side 10 --speed 2.5 --altitude 5 --laps 1 --log-csv square.csv
```

### Python Navigation (Live PX4 SITL or Pixhawk Hardware)

```bash
pip install -r navigation/requirements.txt
python -m navigation.square_mission --system udp://:14540 --side 10 --speed 2.5 --altitude 5 --end-action rtl
```

### C++17 BLDC Core Build & Tests (Standalone)

Using CMake:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/bldc_bench_demo
```

Or with `make` / `g++`:

```bash
make test-cpp
make demo
```

### Integrating Into `PX4-Autopilot`

1. Copy `px4_modules/bldc_motor_control` into `<PX4-Autopilot>/src/modules/bldc_motor_control`.
2. Copy `msg/BldcMotorCommand.msg` and `msg/BldcMotorStatus.msg` into `<PX4-Autopilot>/msg/` and add them to `<PX4-Autopilot>/msg/CMakeLists.txt`.
3. Enable `MODULES_BLDC_MOTOR_CONTROL` in your board Kconfig (`menuconfig` or `.px4board`).
4. Build and flash your target Pixhawk firmware (or `make px4_sitl gz_x500` for simulation), then interact from the MAVLink/NuttX console:

```sh
bldc_motor_control start
bldc_motor_control test 0 1400          # spin motor 0 only (remove props!)
bldc_motor_control test-all 1350 0x0F   # spin motors 0-3
bldc_motor_control ramp 1600 2.0        # ramp up, hold 2 s, ramp down
bldc_motor_control rpm 5000             # closed-loop PID RPM tracking
bldc_motor_control status
bldc_motor_control kill                 # immediate cutoff + latch fault
bldc_motor_control reset                # clear latch while disarmed
```

> **Safety Notice:** Always remove propellers during bench motor testing and verify ESC pulse-width calibration (`BLDC_PWM_DISARM`, `BLDC_PWM_IDLE`, `BLDC_PWM_MAX`) and safety limits (`BLDC_CURR_MAX`, `BLDC_TEMP_MAX`, `BLDC_VOLT_MIN`) before arming real hardware.

---

## Verification Status

Locally verified on Windows (Python 3.13 + MSYS2 `g++ 15.2.0`):
- **Python navigation tests:** `9/9` passed (`python -m unittest discover -s navigation/tests -v`).
- **Python dry-run simulation (10 m square, 2.5 m/s, 5 m alt):** completed in `22.3 s` (`224` samples, `rms_xte=0.024 m`, `max_xte=0.060 m`, `rms_alt=0.000 m`, `return_err=0.289 m`).
- **Python syntax check:** `py_compile` passed across all modules including `mavsdk_adapter.py`.
- **C++17 strict compile:** `test_bldc_control`, `bldc_bench_demo`, and `stm32_study/sensor_config_reference.hpp` compiled cleanly with `-std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror`.
- **C++ executable run & live PX4 build:** local execution of freshly built `.exe` binaries is blocked by Windows Application Control policy on the development machine; full C++ unit test execution and the bench simulation demo are configured to run on Linux via [`.github/workflows/ci.yml`](.github/workflows/ci.yml). Full firmware compilation and flight testing require a `PX4-Autopilot` workspace / Pixhawk hardware.

---

## License

MIT — see [`LICENSE`](LICENSE).
