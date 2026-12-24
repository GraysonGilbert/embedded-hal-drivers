#pragma once

#include <cstdint>

namespace hal {

enum class BusStatus : uint8_t {
    Ok = 0,
    Error,
    Busy,
    Timeout,
    InvalidArg,
};

// Zero-allocation callback safe to invoke from an ISR
struct TransferCallback {
    void (*fn)(void* ctx, BusStatus status) = nullptr;
    void* ctx = nullptr;

    void invoke(BusStatus status) const {
        if (fn != nullptr) {
            fn(ctx, status);
        }
    }
};

}  // namespace hal