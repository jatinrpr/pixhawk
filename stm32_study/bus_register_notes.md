# STM32 Sensor Bus & Protocol Study Notes

Quick reference notes captured during hardware bring-up and datasheet review of Pixhawk FMU sensor buses.

## 1. Reference Bus Mapping (Typical Pixhawk 4 / 6X Class)

| Sensor | Function | Interface | Bus Speed | Addr / CS Note | Typical ODR |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `ICM-42688-P` | 6-axis IMU (accel + gyro) | SPI (Mode 0/3) | Up to 24 MHz (1–10 MHz typical) | Active-low `CS`, DMA burst read | 1–8 kHz |
| `BMI088` | Redundant 6-axis IMU | SPI (separate CS for accel & gyro) | Up to 10 MHz | Two independent `CS` lines | 1–2 kHz |
| `MS5611` | Barometric pressure + temp | SPI / I2C | SPI up to 20 MHz / I2C 400 kHz | I2C `0x76` or `0x77` | 50–100 Hz |
| `BMP388` | Secondary barometer | I2C / SPI | I2C 400 kHz / SPI 10 MHz | I2C `0x76` or `0x77` | 50–100 Hz |
| `IST8310` | 3-axis magnetometer | I2C | 400 kHz (Fast Mode) | Fixed I2C `0x0E` | 50–100 Hz |
| `INA226` | Bus voltage / current monitor | I2C | 400 kHz | Configurable `0x40`–`0x4F` | 50–200 Hz |

## 2. SPI Transaction Checklist (STM32)

1. Confirm clock polarity/phase (`CPOL`, `CPHA`) matches the sensor datasheet before the first `WHO_AM_I` read.
2. Perform sensor configuration reads/writes at conservative clock speed (`<= 1 MHz`) before switching to high-speed FIFO DMA bursts.
3. For read transfers, set bit 7 (`reg | 0x80`) on standard Bosch/InvenSense register maps; verify `WHO_AM_I` matches expected silicon ID during probe.
4. Keep `CS` low across multi-byte burst reads (e.g., 14 bytes: `ACCEL_X/Y/Z`, `TEMP`, `GYRO_X/Y/Z`) so samples remain time-coherent.
5. Align DMA receive buffers to cache line boundaries (32 bytes) on STM32H7 Cortex-M7 when D-Cache is enabled.

## 3. I2C Bring-Up Checklist (STM32)

1. Verify external pull-up resistors (`2.2 kΩ` for 400 kHz short buses, `4.7 kΩ` for 100 kHz or slightly longer external mast harnesses).
2. Confirm no 7-bit address collisions across internal and external devices sharing the bus.
3. Enable analog + digital noise filters where supported by STM32 I2C v2 peripherals.
4. Handle `NACK` and `ARLO` (arbitration lost) errors gracefully with bounded retries and a 9-clock bus-recovery sequence if `SDA` stays stuck low.

## 4. PWM Output Timing (BLDC ESCs)

| Parameter | Standard PWM | OneShot125 |
| :--- | :--- | :--- |
| Frame rate | 50–400 Hz | Up to 4 kHz |
| Minimum / Disarmed pulse | `1000 µs` | `125 µs` |
| Maximum pulse | `2000 µs` | `250 µs` |
| Resolution (1 MHz timer tick) | 1000 steps (1 µs) | Needs higher timer clock (e.g., 8–16 MHz) |

The `px4_modules/bldc_motor_control` module defaults to standard `1000–2000 µs` PWM via PX4's `actuator_outputs` topic so it works out of the box with standard hobby and industrial Flying-EV ESCs.
