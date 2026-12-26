#include "lp5868.hpp"

#include <array>

namespace drivers {

Lp5868::Lp5868(hal::II2cBus& i2c, uint8_t base_addr_7bit, hal::IDelay& delay)
    : i2c_(i2c), base_addr_7bit_(base_addr_7bit), delay_(delay) {}

hal::BusStatus Lp5868::init() {
    return init(Config{});
}

hal::BusStatus Lp5868::init(const Config& cfg) {
    if (base_addr_7bit_ > 0x7FU || cfg.scan_lines == 0U ||
        cfg.scan_lines > kNumScanLines) {
        return hal::BusStatus::InvalidArg;
    }

    auto status = i2c_.probe(pageAddress(kRegChipEn));
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    // Soft reset restores default Dot_onoff (0xFF), CC (0x40), DC (0x80), and PWM (0x00)
    status = writeReg(kRegReset, kResetMagic);
    if (status != hal::BusStatus::Ok) {
        return status;
    }
    delay_.delayMs(2);

    // Exit standby mode before writing active configuration
    status = writeReg(kRegChipEn, kChipEnable);
    if (status != hal::BusStatus::Ok) {
        return status;
    }
    delay_.delayUs(200);

    const uint8_t dev_initial = static_cast<uint8_t>(
        ((cfg.scan_lines & 0x0FU) << 3U) |
        ((static_cast<uint8_t>(cfg.refresh_mode) & 0x03U) << 1U) |
        (static_cast<uint8_t>(cfg.pwm_freq) & 0x01U));

    status = writeReg(kRegDevInitial, dev_initial);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    const uint8_t dev_config3 = static_cast<uint8_t>(
        kDevConfig3DeghostDefault |
        ((static_cast<uint8_t>(cfg.max_current) & 0x07U) << 1U));

    status = writeReg(kRegDevConfig3, dev_config3);
    if (status != hal::BusStatus::Ok) {
        return status;
    }

    return setGlobalBrightness(cfg.global_brightness);
}

hal::BusStatus Lp5868::setGlobalBrightness(uint8_t brightness) {
    return writeReg(kRegGlobalBri, brightness);
}

hal::BusStatus Lp5868::setDotPwm(uint8_t dot_index, uint8_t pwm) {
    if (dot_index >= kNumLeds) {
        return hal::BusStatus::InvalidArg;
    }
    return writeReg(static_cast<uint16_t>(kRegPwmBriBase + dot_index), pwm);
}

hal::BusStatus Lp5868::clearBlocking() {
    std::array<uint8_t, kNumLeds> zeros{};
    return writeFrame8BitBlocking(zeros);
}

hal::BusStatus Lp5868::writeFrame8BitBlocking(std::span<const uint8_t, kNumLeds> frame) {
    return writeRegs(kRegPwmBriBase, frame);
}

hal::BusStatus Lp5868::writeFrame8BitAsync(std::span<const uint8_t, kNumLeds> frame,
                                           hal::TransferCallback cb) {
    if (base_addr_7bit_ > 0x7FU) {
        return hal::BusStatus::InvalidArg;
    }

    return i2c_.writeMemAsync(pageAddress(kRegPwmBriBase),
                              static_cast<uint8_t>(kRegPwmBriBase & 0xFFU),
                              frame,
                              cb);
}

hal::BusStatus Lp5868::writeReg(uint16_t reg, uint8_t value) {
    return writeRegs(reg, std::span<const uint8_t>(&value, 1));
}

hal::BusStatus Lp5868::readReg(uint16_t reg, uint8_t& value) {
    return readRegs(reg, std::span<uint8_t>(&value, 1));
}

hal::BusStatus Lp5868::writeRegs(uint16_t reg, std::span<const uint8_t> data) {
    if (base_addr_7bit_ > 0x7FU || !fitsInPage(reg, data.size())) {
        return hal::BusStatus::InvalidArg;
    }

    return i2c_.writeMemBlocking(pageAddress(reg),
                                 static_cast<uint8_t>(reg & 0xFFU),
                                 data);
}

hal::BusStatus Lp5868::readRegs(uint16_t reg, std::span<uint8_t> out) {
    if (base_addr_7bit_ > 0x7FU || !fitsInPage(reg, out.size())) {
        return hal::BusStatus::InvalidArg;
    }

    return i2c_.readMemBlocking(pageAddress(reg),
                                static_cast<uint8_t>(reg & 0xFFU),
                                out);
}

uint8_t Lp5868::pageAddress(uint16_t reg) const {
    return static_cast<uint8_t>((base_addr_7bit_ & 0xFCU) | ((reg >> 8U) & 0x03U));
}

bool Lp5868::fitsInPage(uint16_t reg, size_t len) {
    if (reg > kMaxRegisterAddr || len == 0U) {
        return false;
    }
    const size_t offset = static_cast<size_t>(reg & 0xFFU);
    return (offset + len) <= 256U;
}

}  // namespace drivers