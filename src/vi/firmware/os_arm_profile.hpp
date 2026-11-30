// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <armv5/core.hpp>
#include <cstddef>
#include <cstdint>
#include <span>

namespace lead_a1 {

inline constexpr std::uint32_t os_code_base = 0xc0000000;
inline constexpr std::uint32_t os_arm0_entry = 0xffff0020;
inline constexpr std::uint32_t os_arm0_control =
    armv5::Registers::System::Mapping::reset_control | 0x2000;

[[nodiscard]] armv5::NativeImage prepare_os_arm(std::span<const std::byte> code,
                                                std::span<const std::byte> arm0);

}
