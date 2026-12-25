#pragma once

#include <cstdint>
#include <span>

namespace drivers::detail {

std::span<const uint8_t> getBmi270ConfigFile();

}  // namespace drivers::detail