// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/serial_eeprom.hpp"

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>

namespace lead_a1 {

void run_jack_os(std::span<const char> bundle,
                 std::uint32_t sample_rate,
                 EepromInput eeprom = {},
                 std::optional<std::filesystem::path> dac_capture = {});

}
