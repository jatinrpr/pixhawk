# Pixhawk Flight Controller Architecture Study

This document summarizes the hardware and middleware study conducted for the **Flying EVs Pixhawk Flight Controller** project, covering STM32 microcontroller partitioning, sensor interfacing over I2C and SPI, and PX4's uORB publish–subscribe middleware.

## 1. Dual-MCU Hardware Architecture (FMU + I/O)

Modern Pixhawk flight controllers (e.g., Pixhawk 4 with STM32F765, Pixhawk 6X with STM32H753) separate high-rate flight control computation from fail-safe actuator I/O using two STM32 microcontrollers:

```mermaid
flowchart TB
    subgraph SENSORS["Onboard & External Sensors"]
        IMU["Dual/Triple IMUs\n(ICM-42688-P / BMI088)"]
        BARO["Barometers\n(MS5611 / BMP388)"]
        MAG["Magnetometer\n(IST8310)"]
        GPS["GNSS Module\n(UART + PPS)"]
        RPM["ESC Telemetry / RPM\n(UART / DShot / Tach)"]
        BATT["Power Module\n(ADC / I2C SMBus)"]
    end

    subgraph FMU["FMU Microcontroller (STM32F7 / H7)"]
        SPI_BUS["SPI Buses (DMA)\n1-20 MHz"]
        I2C_BUS["I2C Buses\n100-400 kHz"]
        UART_BUS["UART / CAN\n(MAVLink, GNSS, Telemetry)"]
        UORB["PX4 uORB Broker\n(lock-free pub/sub)"]
        EST["EKF2 State Estimator"]
        CTRL["Flight & BLDC Control\n(ScheduledWorkItem)"]
        MAV["MAVLink Interface\n(MAVSDK Offboard)"]
    end

    subgraph IO["I/O Coprocessor (STM32F1 / F3)"]
        SAFETY["Hardware Safety Switch\n& Failsafe Watchdog"]
        TIM["Timer PWM Channels\n(50-400 Hz / 1000-2000 us)"]
    end

    subgraph ACT["Flying EV Propulsion"]
        ESC["BLDC ESCs (x4..x8)"]
        MOT["Brushless Motors"]
    end

    IMU --> SPI_BUS
    BARO --> SPI_BUS
    BARO --> I2C_BUS
    MAG --> I2C_BUS
    BATT --> I2C_BUS
    GPS --> UART_BUS
    RPM --> UART_BUS

    SPI_BUS --> UORB
    I2C_BUS --> UORB
    UART_BUS --> UORB
    UORB --> EST
    EST --> UORB
    UORB --> CTRL
    MAV <--> UORB
    CTRL -->|"uORB: actuator_outputs"| TIM
    SAFETY --> TIM
    TIM -->|"PWM / DShot"| ESC
    ESC --> MOT
    MOT -.->|"RPM / Temp / Current"| RPM
```

### MCU Responsibilities

| Subsystem | Representative STM32 | Key Peripherals | Responsibility |
| :--- | :--- | :--- | :--- |
| **FMU (Flight Management Unit)** | STM32F765 (216 MHz, Cortex-M7) / STM32H753 (480 MHz, Cortex-M7) | FPU (double precision on H7), DMA, multiple SPI/I2C/UART/FDCAN, timers, SDIO | Runs NuttX RTOS, sensor drivers, EKF2, attitude/position controllers, custom `bldc_motor_control` module, MAVLink, and SD logging |
| **I/O Coprocessor** | STM32F103 / STM32F302 (Cortex-M3/M4) | Dedicated PWM timer banks, RC receiver capture (SBUS/PPM), watchdog | Hardware safety switch gating, RC manual override if FMU hangs, failsafe PWM output |

Key architectural takeaways for Flying EVs:
1. **Isolated power rails & brownout protection**: Separate 3.3 V LDO rails for analog/IMU sensors and digital logic suppress ESC switching noise.
2. **Sensor redundancy**: Dual or triple IMUs on independent SPI buses allow PX4's `sensors` voter to detect drift, vibration clipping, or single-bus failure in flight.
3. **Deterministic scheduling**: NuttX RTOS with high-priority work queues (`wq:rate_ctrl`, `wq:hp_default`) bounds control loop jitter below hundreds of microseconds.

---

## 2. Sensor Interfacing: I2C vs. SPI

Choosing the right bus is governed by update rate, bus contention, cable length, and fault isolation.

| Parameter | SPI (Serial Peripheral Interface) | I2C (Inter-Integrated Circuit) |
| :--- | :--- | :--- |
| **Topology** | 4-wire full-duplex (`SCK`, `MOSI`, `MISO`, active-low `CS` per slave) | 2-wire half-duplex open-drain (`SCL`, `SDA`) with pull-up resistors |
| **Typical Speed on Pixhawk** | 1 MHz (config) to 10–20 MHz (burst FIFO reads) | 100 kHz (Standard) or 400 kHz (Fast Mode) |
| **Addressing** | Dedicated chip-select GPIO (`CS`) per device | 7-bit device address (e.g., `0x0E` for IST8310, `0x76/0x77` for BMP388) |
| **Determinism & Throughput** | High; DMA burst transfers free CPU between interrupts | Moderate; ACK/NACK overhead, clock stretching, and bus lockup risk |
| **Noise / Cable Length** | Push-pull signals; best on-PCB (short traces) | Lower slew rate with 2.2–4.7 kΩ pull-ups; tolerates short external mast cables |
| **Typical Sensors** | IMUs (`ICM-42688-P`, `BMI088`), high-rate baro (`MS5611`) | External magnetometers (`IST8310`), airspeed (`MS4525DO`), power monitors (`INA226`) |

### Engineering Practices Observed on Pixhawk
- **SPI bus isolation**: High-rate IMUs should not share a bus with slow flash chips or noisy peripherals; keep `CS` asserted low only for the transaction and always configure SPI mode (`CPOL`/`CPHA`) explicitly per sensor datasheet.
- **I2C recovery**: If a slave holds `SDA` low across an MCU reset, toggle `SCL` 9 clock pulses followed by a `STOP` condition before re-initializing the peripheral.
- **External magnetometer mounting**: Mounting `IST8310` on a GPS mast away from high-current BLDC phase wires minimizes hard-iron and soft-iron magnetic distortion during high-throttle climbs.

---

## 3. PX4 Middleware: uORB (Micro Object Request Broker)

PX4 decouples drivers, estimators, controllers, and telemetry via **uORB**, a lightweight asynchronous publish–subscribe IPC mechanism built on shared memory inside NuttX (and POSIX/Linux in SITL):

```mermaid
flowchart LR
    CMD["BldcMotorCommand\n(CLI / Companion / MAVLink)"] -->|"publish"| ORB1["/obj/bldc_motor_command"]
    ESC["ESC Telemetry Driver\n(UART / DShot)"] -->|"publish"| ORB2["/obj/esc_status"]
    VS["Commander\n(Arm / Kill State)"] -->|"publish"| ORB3["/obj/vehicle_status"]

    ORB1 -->|"uORB::Subscription"| MOD["bldc_motor_control\n(ScheduledWorkItem @ 250 Hz)"]
    ORB2 -->|"uORB::Subscription"| MOD
    ORB3 -->|"uORB::Subscription"| MOD

    MOD -->|"publish"| ORB4["/obj/actuator_outputs"]
    MOD -->|"publish"| ORB5["/obj/bldc_motor_status"]

    ORB4 --> PWM["PWM / DShot Output Driver"]
    ORB5 --> LOG["SD Logger & MAVLink"]
```

### Core uORB Concepts Used in This Project
1. **Message definitions (`.msg`)**: Strongly typed schemas compiled by PX4's build system into C/C++ structs (`bldc_motor_command_s`, `bldc_motor_status_s`). Every message starts with `uint64 timestamp` (microseconds since boot via `hrt_absolute_time()`).
2. **Non-blocking `copy()` / `update()`**: Consumers call `Subscription::update(&msg)` which returns `true` only when a newer generation exists — preventing redundant processing without mutex contention.
3. **Rate-limited subscriptions**: `SubscriptionInterval` throttles low-priority topics such as `parameter_update` (e.g., 1 Hz) while control topics run at 250–400 Hz.
4. **Work queue execution**: Inheriting from `px4::ScheduledWorkItem` runs `Run()` on a deterministic timer (`ScheduleOnInterval(4_ms)` for 250 Hz) with minimal stack footprint — ideal for STM32 SRAM budgets.
5. **Single source of truth for safety**: `bldc_motor_control` subscribes to `vehicle_status` (armed state, failsafe/kill flags) and publishes PWM commands to `actuator_outputs` rather than poking timer registers directly, preserving PX4's hardware safety chain.
