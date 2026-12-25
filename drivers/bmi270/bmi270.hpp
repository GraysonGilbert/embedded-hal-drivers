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

    Bmi270(hal::ISpiBus& spi, hal::IDelay& delay);

    // Full startup sequence: soft reset, SPI switch, CHIP_ID check, 8 KB config upload
    hal::BusStatus init();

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
    static constexpr uint8_t kRegInternalStatus = 0x21;
    static constexpr uint8_t kRegInitCtrl = 0x59;
    static constexpr uint8_t kRegInitAddr0 = 0x5B;
    static constexpr uint8_t kRegInitAddr1 = 0x5C;
    static constexpr uint8_t kRegInitData = 0x5E;
    static constexpr uint8_t kRegPwrConf = 0x7C;
    static constexpr uint8_t kRegCmd = 0x7E;

    static constexpr uint8_t kCmdSoftReset = 0xB6;
    static constexpr uint8_t kInitStatusMask = 0x0F;
    static constexpr uint8_t kInitStatusOk = 0x01;
    static constexpr uint8_t kInitStatusErr = 0x02;

    static constexpr uint8_t kSpiReadBit = 0x80;
    static constexpr uint8_t kSpiWriteMask = 0x7F;
    static constexpr size_t kMaxTransferBytes = 64;
    static constexpr size_t kConfigChunkBytes = 64;

    static_assert(kConfigChunkBytes <= kMaxTransferBytes && (kConfigChunkBytes % 2) == 0,
                  "Config chunk size must be even and fit within max SPI transfer size");

    hal::BusStatus uploadConfigFile();

    hal::ISpiBus& spi_;
    hal::IDelay& delay_;
};

}  // namespace drivers