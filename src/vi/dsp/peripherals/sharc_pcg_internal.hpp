// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "vi/dsp/peripherals/sharc_pcg.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1::pcg_detail {
struct Tap {
  unsigned int unit;
  unsigned int lane;
};

inline constexpr unsigned int units = 4;
inline constexpr unsigned int lanes = 2;
inline constexpr std::uint32_t divider_mask = 0xfffff;

[[nodiscard]] inline unsigned int control_word(unsigned int unit) {
  return ((unit / 2) * 6) + ((unit % 2) * 2);
}

[[nodiscard]] inline std::uint8_t mask(unsigned int unit, unsigned int lane) {
  return static_cast<std::uint8_t>(1U << ((unit * 2) + lane));
}

[[nodiscard]] inline bool
enabled(const SharcPcgState &state, unsigned int unit, unsigned int lane) {
  constexpr std::uint32_t clock = 0x80000000;
  constexpr std::uint32_t frame = 0x40000000;
  return (state.registers[control_word(unit)] & (lane == 0 ? clock : frame)) != 0;
}

[[nodiscard]] inline std::uint32_t
divider(const SharcPcgState &state, unsigned int unit, unsigned int lane) {
  return state.registers[control_word(unit) + (lane == 0 ? 1U : 0U)] & divider_mask;
}

[[nodiscard]] inline std::uint32_t phase(const SharcPcgState &state, unsigned int unit) {
  constexpr unsigned int shift = 20;
  constexpr unsigned int half_bits = 10;
  const auto first = control_word(unit);
  return (((state.registers[first] >> shift) & ((1U << half_bits) - 1)) << half_bits) |
         ((state.registers[first + 1] >> shift) & ((1U << half_bits) - 1));
}

[[nodiscard]] inline std::uint32_t pulse(const SharcPcgState &state, unsigned int unit) {
  constexpr unsigned int shift = 16;
  constexpr unsigned int field = 0xffff;
  return (state.registers[((unit / 2) * 6) + 4] >> ((unit % 2) * shift)) & field;
}

[[nodiscard]] inline std::uint32_t sync(const SharcPcgState &state, unsigned int unit) {
  constexpr unsigned int shift = 16;
  return (state.registers[((unit / 2) * 6) + 5] >> ((unit % 2) * shift)) & 15U;
}

[[nodiscard]] inline unsigned int source(const SharcPcgState &state, Tap tap) {
  const auto selected = sync(state, tap.unit);
  const auto override = tap.lane == 0 ? 4U : 8U;
  if ((selected & override) != 0) { return 1; } // PCLK overrides CLKIN/EXT.
  constexpr std::uint32_t clock_external = 0x80000000;
  constexpr std::uint32_t frame_external = 0x40000000;
  const auto external = tap.lane == 0 ? clock_external : frame_external;
  return (state.registers[control_word(tap.unit) + 1] & external) != 0 ? tap.unit + 2 : 0U;
}

void validate(const SharcPcgState &state);
void configure(SharcPcgState &next, const SharcPcgState &before);
void edge(SharcPcgState &state,
          unsigned int unit,
          unsigned int lane,
          std::optional<bool> before,
          std::optional<bool> after);
}
