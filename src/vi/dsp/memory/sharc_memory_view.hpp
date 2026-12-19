// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_memory.hpp"

#include <cstdint>

namespace lead_a1 {

inline constexpr std::uint32_t sharc_normal_ram_first = 0x80000;
inline constexpr std::uint32_t sharc_normal_bank_words = 0x20000;

// Address geometry only: mapping, permissions and data knowledge remain separate.
struct SharcMemoryView {
  unsigned int bank{};
  std::uint32_t cell{};
  unsigned int cells{};
  unsigned int shift{};
  bool operator==(const SharcMemoryView &) const = default;
};

[[nodiscard]] SharcMemoryView sharc_memory_view(SharcAccess access);

}
