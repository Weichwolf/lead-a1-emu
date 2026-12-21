// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/pcm_output.hpp"

#include <optional>

namespace lead_a1 {

void PcmFrameAssembler::synchronize_half(bool high) noexcept {
  *this = {};
  phase_ = high;
}

std::optional<PcmOutputFrame> PcmFrameAssembler::begin_half(bool high) noexcept {
  std::optional<PcmOutputFrame> completed;
  if (!phase_ || *phase_ == high || !half_) {
    high_.reset();
  } else if (*phase_) {
    high_ = half_;
  } else {
    if (high_) { completed = PcmOutputFrame{.high = *high_, .low = *half_}; }
    high_.reset();
  }
  phase_ = high;
  half_.reset();
  synchronized_ = true;
  return completed;
}

void PcmFrameAssembler::complete_half(bool high, PcmOutputHalfFrame half) noexcept {
  if (phase_ == high && synchronized_) { half_ = half; }
}

}
