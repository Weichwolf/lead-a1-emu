// SPDX-License-Identifier: GPL-3.0-only
#include "host/audio/dac_pcm.hpp"

#include "vi/board/pcm_output.hpp"

#include <array>
#include <bit>
#include <cstdint>

namespace lead_a1 {
namespace {

float sample(std::uint32_t word) noexcept {
  constexpr std::uint32_t converter_bits = 0xffffff00;
  constexpr auto full_scale = 0x1p-31F;
  return static_cast<float>(std::bit_cast<std::int32_t>(word & converter_bits)) * full_scale;
}

}

std::array<float, 4> dac_pcm(const PcmOutputFrame &frame) noexcept {
  return {sample(frame.high.words[0]),
          sample(frame.low.words[0]),
          sample(frame.high.words[1]),
          sample(frame.low.words[1])};
}

}
