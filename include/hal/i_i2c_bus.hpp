#pragma once

#include <cstdint>
#include <span>

#include "hal/bus_types.hpp"

namespace hal {

class II2cBus {
public:
    virtual ~II2cBus() = default;

    virtual BusStatus probe(uint8_t dev_addr_7bit) = 0;

    virtual BusStatus writeMemBlocking(uint8_t dev_addr_7bit,
                                       uint8_t mem_addr,
                                       std::span<const uint8_t> data) = 0;

    virtual BusStatus readMemBlocking(uint8_t dev_addr_7bit,
                                      uint8_t mem_addr,
                                      std::span<uint8_t> data) = 0;

    // Buffer backing `data` must remain valid in SRAM until `cb` fires
    virtual BusStatus writeMemAsync(uint8_t dev_addr_7bit,
                                    uint8_t mem_addr,
                                    std::span<const uint8_t> data,
                                    TransferCallback cb) = 0;
};

}  // namespace hal