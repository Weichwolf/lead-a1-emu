// SPDX-License-Identifier: GPL-3.0-only
#include "host/linux/jack/dac_pcm.hpp"

#include "host/linux/jack/endpoint.hpp"
#include "vi/board/dac_serial.hpp"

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

JackPcmFrame dac_pcm(const DacSerialFrame &frame) noexcept {
  return {sample(frame.high.words[0]),
          sample(frame.low.words[0]),
          sample(frame.high.words[1]),
          sample(frame.low.words[1])};
}

}
