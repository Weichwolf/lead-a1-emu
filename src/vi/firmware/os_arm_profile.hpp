// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <armv5/core.hpp>
#include <cstddef>
#include <cstdint>
#include <span>

namespace lead_a1 {

inline constexpr std::uint32_t os_code_base = 0xc0000000;
inline constexpr std::uint32_t os_arm_local_base = 0xffff0000;
inline constexpr std::uint32_t os_arm_shared_base = 0x80000000;
inline constexpr std::uint32_t os_foreground_entry = 0xc0159da4;
inline constexpr std::uint32_t os_application_variant = 0;
inline constexpr std::uint32_t os_arm0_entry = 0xffff0020;
inline constexpr std::uint32_t os_arm0_control =
    armv5::Registers::System::Mapping::reset_control | 0x2000;

enum class OsArmProfile : std::uint8_t { startup_reference, a1r_application };

[[nodiscard]] armv5::NativeImage prepare_os_arm(std::span<const std::byte> code,
                                                std::span<const std::byte> arm0,
                                                OsArmProfile profile);

struct OsArmMemoryView {
  std::span<const std::byte> code;
  std::span<const std::byte> local;
  std::span<const std::byte> shared;
};

[[nodiscard]] armv5::NativeImage prepare_os_irq(const OsArmMemoryView &memory,
                                                OsArmProfile profile);

}
