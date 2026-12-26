#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "hal/bus_types.hpp"
#include "hal/i_delay.hpp"
#include "hal/i_i2c_bus.hpp"

namespace drivers {

class Lp5868 {
public:
    static constexpr size_t kNumScanLines = 8;
    static constexpr size_t kNumCurrentSinks = 18;
    static constexpr size_t kNumLeds = kNumScanLines * kNumCurrentSinks;  // 144

    enum class RefreshMode : uint8_t {
        Mode1_8BitImmediate = 0x00,
        Mode2_8BitVsync = 0x01,
        Mode3_16BitVsync = 0x02,
    };

    enum class PwmFrequency : uint8_t {
        Khz125 = 0x00,
        Khz62_5 = 0x01,
    };

    enum class MaxCurrent : uint8_t {
        Ma3 = 0x00,
        Ma5 = 0x01,
        Ma10 = 0x02,
        Ma15 = 0x03,
        Ma20 = 0x04,
        Ma30 = 0x05,
        Ma40 = 0x06,
        Ma50 = 0x07,
    };

    struct Config {
        uint8_t scan_lines = static_cast<uint8_t>(kNumScanLines);
        RefreshMode refresh_mode = RefreshMode::Mode1_8BitImmediate;
        PwmFrequency pwm_freq = PwmFrequency::Khz125;
        MaxCurrent max_current = MaxCurrent::Ma5;
        uint8_t global_brightness = 0x40;
    };

    Lp5868(hal::II2cBus& i2c, uint8_t base_addr_7bit, hal::IDelay& delay);

    hal::BusStatus init();
    hal::BusStatus init(const Config& cfg);

    hal::BusStatus setGlobalBrightness(uint8_t brightness);
    hal::BusStatus setDotPwm(uint8_t dot_index, uint8_t pwm);
    hal::BusStatus clearBlocking();

    hal::BusStatus writeFrame8BitBlocking(std::span<const uint8_t, kNumLeds> frame);

    // Buffer backing `frame` must stay alive in SRAM until `cb` fires
    hal::BusStatus writeFrame8BitAsync(std::span<const uint8_t, kNumLeds> frame,
                                       hal::TransferCallback cb);

    hal::BusStatus writeReg(uint16_t reg, uint8_t value);
    hal::BusStatus readReg(uint16_t reg, uint8_t& value);
    hal::BusStatus writeRegs(uint16_t reg, std::span<const uint8_t> data);
    hal::BusStatus readRegs(uint16_t reg, std::span<uint8_t> out);

private:
    static constexpr uint16_t kRegChipEn = 0x000;
    static constexpr uint16_t kRegDevInitial = 0x001;
    static constexpr uint16_t kRegDevConfig3 = 0x004;
    static constexpr uint16_t kRegGlobalBri = 0x005;
    static constexpr uint16_t kRegReset = 0x0A9;
    static constexpr uint16_t kRegPwmBriBase = 0x200;
    static constexpr uint16_t kMaxRegisterAddr = 0x3FF;

    static constexpr uint8_t kChipEnable = 0x01;
    static constexpr uint8_t kResetMagic = 0xFF;
    // Preserves default Down_Deghost (01), Up_Deghost (01), and Up_Deghost_Enable (1)
    static constexpr uint8_t kDevConfig3DeghostDefault = 0x51;

    uint8_t pageAddress(uint16_t reg) const;
    static bool fitsInPage(uint16_t reg, size_t len);

    hal::II2cBus& i2c_;
    uint8_t base_addr_7bit_;
    hal::IDelay& delay_;
};

}  // namespace drivers