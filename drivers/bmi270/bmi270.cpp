#include "bmi270.hpp"

#include <algorithm>
#include <array>

namespace drivers {

Bmi270::Bmi270(hal::ISpiBus& spi, hal::IDelay& delay)
    : spi_(spi), delay_(delay) {}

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

}  // namespace drivers