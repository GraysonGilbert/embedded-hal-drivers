#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "hal/bus_types.hpp"
#include "hal/i_delay.hpp"
#include "hal/i_spi_bus.hpp"

namespace drivers {

class Bmi270 {
public:
    static constexpr uint8_t kExpectedChipId = 0x24;

    enum class AccelRange : uint8_t {
        G2 = 0x00,
        G4 = 0x01,
        G8 = 0x02,
        G16 = 0x03,
    };

    enum class GyroRange : uint8_t {
        Dps2000 = 0x00,
        Dps1000 = 0x01,
        Dps500 = 0x02,
        Dps250 = 0x03,
        Dps125 = 0x04,
    };

    enum class Odr : uint8_t {
        Hz100 = 0x08,
        Hz200 = 0x09,
        Hz400 = 0x0A,
    };

    struct Config {
        AccelRange accel_range = AccelRange::G4;
        GyroRange gyro_range = GyroRange::Dps500;
        Odr odr = Odr::Hz200;
    };

    struct Vec3f {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct Sample {
        Vec3f accel_mps2{};
        Vec3f gyro_rads{};
    };

    Bmi270(hal::ISpiBus& spi, hal::IDelay& delay);

    // Full startup sequence: soft reset, SPI switch, CHIP_ID check, 8 KB config upload
    hal::BusStatus init();

    // Configures ODR/ranges and enables accelerometer, gyroscope, and temp sensor
    hal::BusStatus configure();
    hal::BusStatus configure(const Config& cfg);

    // Burst-reads 6-axis accel + gyro data and converts to SI units
    hal::BusStatus readSample(Sample& out);

    // Switches BMI270 from default I2C mode to SPI mode via a dummy read
    hal::BusStatus switchToSpi();

    // Reads CHIP_ID register (0x00); expected value is kExpectedChipId (0x24)
    hal::BusStatus readChipId(uint8_t& chip_id);

    // Reads INTERNAL_STATUS register (0x21); bits [3:0] == 0x01 indicates init_ok
    hal::BusStatus readInternalStatus(uint8_t& status);

    hal::BusStatus readReg(uint8_t reg, uint8_t& value);
    hal::BusStatus writeReg(uint8_t reg, uint8_t value);
    hal::BusStatus readRegs(uint8_t reg, std::span<uint8_t> out);
    hal::BusStatus writeRegs(uint8_t reg, std::span<const uint8_t> data);

private:
    static constexpr uint8_t kRegChipId = 0x00;
    static constexpr uint8_t kRegDataStart = 0x0C;  // DATA_8 (ACC_X_LSB) .. DATA_19 (GYR_Z_MSB)
    static constexpr uint8_t kRegInternalStatus = 0x21;
    static constexpr uint8_t kRegAccConf = 0x40;
    static constexpr uint8_t kRegAccRange = 0x41;
    static constexpr uint8_t kRegGyrConf = 0x42;
    static constexpr uint8_t kRegGyrRange = 0x43;
    static constexpr uint8_t kRegInitCtrl = 0x59;
    static constexpr uint8_t kRegInitAddr0 = 0x5B;
    static constexpr uint8_t kRegInitAddr1 = 0x5C;
    static constexpr uint8_t kRegInitData = 0x5E;
    static constexpr uint8_t kRegPwrConf = 0x7C;
    static constexpr uint8_t kRegPwrCtrl = 0x7D;
    static constexpr uint8_t kRegCmd = 0x7E;

    static constexpr uint8_t kCmdSoftReset = 0xB6;
    static constexpr uint8_t kInitStatusMask = 0x0F;
    static constexpr uint8_t kInitStatusOk = 0x01;
    static constexpr uint8_t kInitStatusErr = 0x02;

    static constexpr uint8_t kPwrConfPerformance = 0x02;  // adv_power_save=0, fifo_self_wake_up=1
    static constexpr uint8_t kPwrCtrlEnableAll = 0x0E;    // temp_en | acc_en | gyr_en
    static constexpr uint8_t kAccConfFilterNormal = 0xA0; // filter_perf=1, bwp=normal (0x02)
    static constexpr uint8_t kGyrConfPerfNormal = 0xE0;   // filter_perf=1, noise_perf=1, bwp=normal

    static constexpr uint8_t kSpiReadBit = 0x80;
    static constexpr uint8_t kSpiWriteMask = 0x7F;
    static constexpr size_t kMaxTransferBytes = 64;
    static constexpr size_t kConfigChunkBytes = 64;

    static_assert(kConfigChunkBytes <= kMaxTransferBytes && (kConfigChunkBytes % 2) == 0,
                  "Config chunk size must be even and fit within max SPI transfer size");

    static float accelScaleMps2(AccelRange range);
    static float gyroScaleRads(GyroRange range);
    static int16_t parseInt16Le(uint8_t lsb, uint8_t msb);

    hal::BusStatus uploadConfigFile();

    hal::ISpiBus& spi_;
    hal::IDelay& delay_;
    float accel_scale_mps2_;
    float gyro_scale_rads_;
};

}  // namespace drivers