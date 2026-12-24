#pragma once

#include <cstdint>
#include <span>

#include "hal/bus_types.hpp"

namespace hal {

class ISpiBus {
public:
    virtual ~ISpiBus() = default;

    // Full-duplex blocking transfer (pass an empty span for tx-only or rx-only)
    virtual BusStatus transferBlocking(std::span<const uint8_t> tx,
                                       std::span<uint8_t> rx) = 0;
};

}  // namespace hal