// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>

namespace lead_a1 {

void run_jack_os(std::span<const char> bundle,
                 std::uint32_t sample_rate,
                 std::span<const std::byte> eeprom = {},
                 std::optional<std::filesystem::path> dac_capture = {});

}
