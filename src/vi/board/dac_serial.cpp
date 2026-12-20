// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/dac_serial.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {
namespace {
constexpr unsigned int word_bits = 32;
}

std::optional<DacSerialFrame> DacSerial::sample(DacSerialPins pins,
                                                std::uint64_t timestamp) noexcept {
  const bool rising = clock_ == false && pins.clock == true;
  clock_ = pins.clock;
  if (!pins.clock) {
    lose_frame();
    return {};
  }
  if (!rising) { return {}; }
  const auto [first, second] = pins.data;
  if (!pins.frame || !first || !second) {
    lose_frame();
    return {};
  }
  return shift(*pins.frame, {*first, *second}, timestamp);
}

void DacSerial::lose_frame() noexcept {
  phase_.reset();
  high_.reset();
  half_ = {};
  bits_ = 0;
  synchronized_ = false;
}

void DacSerial::synchronize_half(bool high) noexcept {
  lose_frame();
  phase_ = high;
}

std::optional<DacSerialFrame> DacSerial::begin_half(bool high) noexcept {
  std::optional<DacSerialFrame> completed;
  if (!phase_ || *phase_ == high || !synchronized_ || bits_ != word_bits) {
    high_.reset();
  } else if (*phase_) {
    high_ = half_;
  } else {
    if (high_) { completed = DacSerialFrame{.high = *high_, .low = half_}; }
    high_.reset();
  }
  phase_ = high;
  bits_ = 0;
  half_ = {};
  synchronized_ = true;
  return completed;
}

void DacSerial::complete_half(bool high, DacSerialHalfFrame half) noexcept {
  // The host can attach after a word has already started.
  if (phase_ != high || !synchronized_) { return; }
  half_ = half;
  bits_ = word_bits;
}

std::optional<DacSerialFrame>
DacSerial::shift(bool frame, std::array<bool, 2> data, std::uint64_t timestamp) noexcept {
  std::optional<DacSerialFrame> completed;
  if (phase_ && *phase_ != frame) { completed = begin_half(frame); }
  phase_ = frame;
  if (!synchronized_ || bits_ > word_bits) { return completed; }
  if (bits_ < word_bits) {
    for (std::size_t lane = 0; lane < data.size(); ++lane) {
      half_.words[lane] = (half_.words[lane] << 1) | static_cast<std::uint32_t>(data[lane]);
    }
    half_.last_edge = timestamp;
  }
  ++bits_;
  return completed;
}

}
