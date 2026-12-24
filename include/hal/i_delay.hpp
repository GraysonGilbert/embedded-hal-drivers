#pragma once

#include <cstdint>

namespace hal {

class IDelay {
public:
    virtual ~IDelay() = default;

    // Yields to the RTOS scheduler (e.g., osDelay) on target hardware
    virtual void delayMs(uint32_t ms) = 0;

    // Cycle-accurate busy-wait (e.g., DWT->CYCCNT) for sub-ms datasheet timing
    virtual void delayUs(uint32_t us) = 0;
};

}  // namespace hal