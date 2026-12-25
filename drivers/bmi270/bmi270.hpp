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

    // Switches BMI270 from default I2C mode to SPI mode via a dummy read
    hal::BusStatus switchToSpi();

    // Reads CHIP_ID register (0x00); expected value is kExpectedChipId (0x24)
    hal::BusStatus readChipId(uint8_t& chip_id);

    hal::BusStatus readReg(uint8_t reg, uint8_t& value);
    hal::BusStatus writeReg(uint8_t reg, uint8_t value);
    hal::BusStatus readRegs(uint8_t reg, std::span<uint8_t> out);
    hal::BusStatus writeRegs(uint8_t reg, std::span<const uint8_t> data);

private:
    static constexpr uint8_t kRegChipId = 0x00;
    static constexpr uint8_t kSpiReadBit = 0x80;
    static constexpr uint8_t kSpiWriteMask = 0x7F;
    static constexpr size_t kMaxTransferBytes = 64;

    hal::ISpiBus& spi_;
    hal::IDelay& delay_;
};

}  // namespace drivers