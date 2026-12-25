#include "bmi270.hpp"

#include <algorithm>
#include <array>

#include "bmi270_config.hpp"

namespace drivers {

Bmi270::Bmi270(hal::ISpiBus& spi, hal::IDelay& delay)
    : spi_(spi), delay_(delay) {}

hal::BusStatus Bmi270::init() {
    // 1. Enter SPI mode and issue a soft reset for a clean state on cold or warm boot
    auto status = switchToSpi();
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    status = writeReg(kRegCmd, kCmdSoftReset);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    // Soft reset returns BMI270 to I2C mode; wait and switch back to SPI
    delay_.delayMs(5);
    status = switchToSpi();
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    // 2. Verify chip identity before writing configuration
    uint8_t chip_id = 0;
    status = readChipId(chip_id);
    if (status != hal::BusStatus::Ok) {
        return status;
    }
    if (chip_id != kExpectedChipId) {
        return hal::BusStatus::Error;
    }

    // 3. Disable advanced power save so the config port is accessible
    status = writeReg(kRegPwrConf, 0x00);
    if (status != hal::BusStatus::Ok) {
        return status;
    }
    delay_.delayUs(500);

    // 4. Prepare, upload, and finalize the 8 KB configuration binary
    status = writeReg(kRegInitCtrl, 0x00);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    status = uploadConfigFile();
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    status = writeReg(kRegInitCtrl, 0x01);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    // 5. Wait for internal controller to verify the config image
    delay_.delayMs(20);
    for (int attempt = 0; attempt < 15; ++attempt) {
        uint8_t internal_status = 0;
        status = readInternalStatus(internal_status);
        if (status != hal::BusStatus::Ok) {
            return status;
        }

        const uint8_t message = static_cast<uint8_t>(internal_status & kInitStatusMask);
        if (message == kInitStatusOk) {
            return hal::BusStatus::Ok;
        }
        if (message == kInitStatusErr) {
            return hal::BusStatus::Error;
        }

        delay_.delayMs(10);
    }

    return hal::BusStatus::Timeout;
}

hal::BusStatus Bmi270::switchToSpi() {
    delay_.delayMs(2);

    uint8_t ignored = 0;
    const auto status = readReg(kRegChipId, ignored);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    delay_.delayUs(200);
    return hal::BusStatus::Ok;
}

hal::BusStatus Bmi270::readChipId(uint8_t& chip_id) {
    return readReg(kRegChipId, chip_id);
}

hal::BusStatus Bmi270::readInternalStatus(uint8_t& status) {
    return readReg(kRegInternalStatus, status);
}

hal::BusStatus Bmi270::readReg(uint8_t reg, uint8_t& value) {
    return readRegs(reg, std::span<uint8_t>(&value, 1));
}

hal::BusStatus Bmi270::writeReg(uint8_t reg, uint8_t value) {
    return writeRegs(reg, std::span<const uint8_t>(&value, 1));
}

hal::BusStatus Bmi270::readRegs(uint8_t reg, std::span<uint8_t> out) {
    if (out.empty() || out.size() > kMaxTransferBytes) {
        return hal::BusStatus::InvalidArg;
    }

    // SPI read frame: [reg | 0x80, dummy_byte, data[0..N-1]]
    std::array<uint8_t, kMaxTransferBytes + 2> tx{};
    std::array<uint8_t, kMaxTransferBytes + 2> rx{};
    tx[0] = static_cast<uint8_t>(reg | kSpiReadBit);

    const size_t frame_len = out.size() + 2;
    const auto status = spi_.transferBlocking(
        std::span<const uint8_t>(tx.data(), frame_len),
        std::span<uint8_t>(rx.data(), frame_len));

    if (status != hal::BusStatus::Ok) {
        return status;
    }

    std::copy_n(rx.data() + 2, out.size(), out.data());
    return hal::BusStatus::Ok;
}

hal::BusStatus Bmi270::writeRegs(uint8_t reg, std::span<const uint8_t> data) {
    if (data.empty() || data.size() > kMaxTransferBytes) {
        return hal::BusStatus::InvalidArg;
    }

    // SPI write frame: [reg & 0x7F, data[0..N-1]] (no dummy byte on writes)
    std::array<uint8_t, kMaxTransferBytes + 1> tx{};
    tx[0] = static_cast<uint8_t>(reg & kSpiWriteMask);
    std::copy_n(data.data(), data.size(), tx.data() + 1);

    const size_t frame_len = data.size() + 1;
    return spi_.transferBlocking(
        std::span<const uint8_t>(tx.data(), frame_len),
        {});
}

hal::BusStatus Bmi270::uploadConfigFile() {
    const auto config = detail::getBmi270ConfigFile();
    if (config.empty() || (config.size() % 2U) != 0U) {
        return hal::BusStatus::InvalidArg;
    }

    for (size_t offset = 0; offset < config.size(); offset += kConfigChunkBytes) {
        const size_t chunk_len = std::min(kConfigChunkBytes, config.size() - offset);
        const uint16_t word_addr = static_cast<uint16_t>(offset / 2U);

        // INIT_ADDR_0 (0x5B) holds bits [3:0]; INIT_ADDR_1 (0x5C) holds bits [11:4]
        const std::array<uint8_t, 2> addr_bytes = {
            static_cast<uint8_t>(word_addr & 0x0FU),
            static_cast<uint8_t>((word_addr >> 4U) & 0xFFU),
        };

        auto status = writeRegs(kRegInitAddr0, addr_bytes);
        if (status != hal::BusStatus::Ok) {
            return status;
        }

        status = writeRegs(kRegInitData, config.subspan(offset, chunk_len));
        if (status != hal::BusStatus::Ok) {
            return status;
        }
    }

    return hal::BusStatus::Ok;
}

}  // namespace drivers