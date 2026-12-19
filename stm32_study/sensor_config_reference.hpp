#ifndef PIXHAWK_STM32_SENSOR_CONFIG_REFERENCE_HPP
#define PIXHAWK_STM32_SENSOR_CONFIG_REFERENCE_HPP

#include <array>
#include <cstdint>

namespace pixhawk::stm32_ref {

enum class BusType : uint8_t {
    SPI = 0,
    I2C = 1,
};

enum class SpiMode : uint8_t {
    Mode0 = 0,  // CPOL=0, CPHA=0
    Mode1 = 1,  // CPOL=0, CPHA=1
    Mode2 = 2,  // CPOL=1, CPHA=0
    Mode3 = 3,  // CPOL=1, CPHA=1
};

struct SensorDescriptor {
    const char* name;
    const char* role;
    BusType bus_type;
    uint8_t bus_index;          // e.g. SPI1 -> 1, I2C2 -> 2
    uint8_t address_or_cs_pin;  // 7-bit I2C addr or logical CS slot
    uint32_t max_clock_hz;
    SpiMode spi_mode;           // Ignored for I2C
    uint8_t who_am_i_reg;       // 0x00 if device lacks WHO_AM_I register
    uint8_t expected_who_am_i;  // 0x00 if not applicable
    uint16_t target_odr_hz;
};

/**
 * Reference descriptor table illustrating typical Pixhawk-class sensor
 * interfacing over STM32 SPI and I2C buses. Values reflect common public
 * datasheet specifications for study and architecture documentation.
 */
inline constexpr std::array<SensorDescriptor, 5> kReferenceSensors{{
    {
        "ICM-42688-P",
        "Primary 6-axis IMU",
        BusType::SPI,
        1,
        0,
        10'000'000,
        SpiMode::Mode0,
        0x75,
        0x47,
        1000,
    },
    {
        "BMI088-Accel",
        "Redundant IMU (Accelerometer)",
        BusType::SPI,
        2,
        1,
        10'000'000,
        SpiMode::Mode0,
        0x00,
        0x1E,
        1000,
    },
    {
        "MS5611",
        "Primary Barometer",
        BusType::SPI,
        4,
        2,
        10'000'000,
        SpiMode::Mode0,
        0x00,
        0x00,
        100,
    },
    {
        "IST8310",
        "External 3-axis Magnetometer",
        BusType::I2C,
        1,
        0x0E,
        400'000,
        SpiMode::Mode0,
        0x00,
        0x10,
        100,
    },
    {
        "BMP388",
        "Secondary Barometer",
        BusType::I2C,
        2,
        0x76,
        400'000,
        SpiMode::Mode0,
        0x00,
        0x50,
        100,
    },
}};

static_assert(kReferenceSensors[0].expected_who_am_i == 0x47, "ICM-42688-P WHO_AM_I mismatch");
static_assert(kReferenceSensors[3].address_or_cs_pin == 0x0E, "IST8310 fixed I2C address mismatch");

}  // namespace pixhawk::stm32_ref

#endif  // PIXHAWK_STM32_SENSOR_CONFIG_REFERENCE_HPP
