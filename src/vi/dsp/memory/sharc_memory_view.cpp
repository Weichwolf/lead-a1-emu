// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/memory/sharc_memory_view.hpp"

#include "vi/dsp/memory/sharc_memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {

SharcMemoryView sharc_memory_view(SharcAccess access) {
  constexpr std::uint32_t short_base = 0x100000;
  constexpr std::uint32_t normal_base = sharc_normal_ram_first;
  constexpr std::uint32_t long_base = 0x40000;
  constexpr std::uint32_t memory_end = 0x200000;
  constexpr std::uint32_t bank_cells = 0x40000;
  constexpr std::uint32_t normal_words = sharc_normal_bank_words;
  constexpr std::uint32_t long_words = 0x10000;
  const auto address = access.address;
  const bool normal_area = address >= normal_base && address < short_base;
  switch (access.width) {
    case SharcWidth::short16:
      if (address >= short_base && address < memory_end) {
        const auto offset = address - short_base;
        return {.bank = offset / bank_cells, .cell = offset % bank_cells, .cells = 1};
      }
      break;
    case SharcWidth::normal32:
      if (normal_area) {
        const auto normal_offset = address - normal_base;
        return {.bank = normal_offset / normal_words,
                .cell = (normal_offset % normal_words) * 2,
                .cells = 2};
      }
      break;
    case SharcWidth::extended40:
    case SharcWidth::wide48:
      if (normal_area) {
        const auto normal_offset = address - normal_base;
        return {.bank = normal_offset / normal_words,
                .cell = (normal_offset % normal_words) * 3,
                .cells = 3,
                .shift = access.width == SharcWidth::extended40 ? 8U : 0U};
      }
      break;
    case SharcWidth::long64:
      if (address >= long_base && address < normal_base) {
        const auto offset = address - long_base;
        return {.bank = offset / long_words, .cell = (offset % long_words) * 4, .cells = 4};
      }
      if (normal_area) {
        const auto normal_offset = address - normal_base;
        const auto offset = normal_offset % normal_words;
        return {.bank = normal_offset / normal_words, .cell = (offset & ~1U) * 2, .cells = 4};
      }
      break;
    default: throw std::invalid_argument("Invalid SHARC word width");
  }
  throw std::runtime_error("Unsupported SHARC address/width view or external memory");
}

}
