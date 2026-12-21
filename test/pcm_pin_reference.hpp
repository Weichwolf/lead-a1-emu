// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/pcm_output.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct PcmReferencePins {
  std::optional<bool> clock;
  std::optional<bool> frame;
  std::array<std::optional<bool>, 2> data;
};

class PcmPinReference {
public:
  [[nodiscard]] bool can_repeat_sample(PcmReferencePins pins) const noexcept {
    return clock_.has_value() && pins.clock == clock_;
  }

  [[nodiscard]] std::optional<PcmOutputFrame> sample(PcmReferencePins pins,
                                                     std::uint64_t timestamp) noexcept;

private:
  [[nodiscard]] std::optional<PcmOutputFrame> begin_half(bool high) noexcept;
  [[nodiscard]] std::optional<PcmOutputFrame>
  shift(bool frame, std::array<bool, 2> data, std::uint64_t timestamp) noexcept;
  void lose_frame() noexcept;

  std::optional<bool> clock_;
  std::optional<bool> phase_;
  std::optional<PcmOutputHalfFrame> high_;
  PcmOutputHalfFrame half_;
  unsigned int bits_{};
  bool synchronized_{};
};

namespace pcm_reference {
inline constexpr unsigned int word_bits = 32;
}

inline std::optional<PcmOutputFrame> PcmPinReference::sample(PcmReferencePins pins,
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

inline void PcmPinReference::lose_frame() noexcept {
  phase_.reset();
  high_.reset();
  half_ = {};
  bits_ = 0;
  synchronized_ = false;
}

inline std::optional<PcmOutputFrame> PcmPinReference::begin_half(bool high) noexcept {
  std::optional<PcmOutputFrame> completed;
  if (!phase_ || *phase_ == high || !synchronized_ || bits_ != pcm_reference::word_bits) {
    high_.reset();
  } else if (*phase_) {
    high_ = half_;
  } else {
    if (high_) { completed = PcmOutputFrame{.high = *high_, .low = half_}; }
    high_.reset();
  }
  phase_ = high;
  bits_ = 0;
  half_ = {};
  synchronized_ = true;
  return completed;
}

inline std::optional<PcmOutputFrame>
PcmPinReference::shift(bool frame, std::array<bool, 2> data, std::uint64_t timestamp) noexcept {
  std::optional<PcmOutputFrame> completed;
  if (phase_ && *phase_ != frame) { completed = begin_half(frame); }
  phase_ = frame;
  if (!synchronized_ || bits_ > pcm_reference::word_bits) { return completed; }
  if (bits_ < pcm_reference::word_bits) {
    for (std::size_t lane = 0; lane < data.size(); ++lane) {
      half_.words[lane] = (half_.words[lane] << 1) | static_cast<std::uint32_t>(data[lane]);
    }
    half_.completed_at = timestamp;
  }
  ++bits_;
  return completed;
}

}
