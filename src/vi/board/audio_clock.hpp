// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_clock.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace lead_a1 {

inline constexpr std::uint32_t arm_reference_hz = 456'000'000;

// VM reference clock. Startup SPORT2 traces contain 4,608 CCLKs per frame.
[[nodiscard]] inline SharcClockRatio application_clock(std::uint32_t sample_rate) {
  constexpr std::uint32_t rate_44_1_khz = 44'100;
  constexpr std::uint32_t rate_48_khz = 48'000;
  if (sample_rate != rate_44_1_khz && sample_rate != rate_48_khz) {
    throw std::invalid_argument("The A1R application clock requires 44.1 or 48 kHz");
  }
  constexpr std::uint32_t sharc_clocks_per_frame = 4'608;
  const auto sharc_hz = sample_rate * sharc_clocks_per_frame;
  const auto divisor = std::gcd(arm_reference_hz, sharc_hz);
  return {.numerator = arm_reference_hz / divisor, .denominator = sharc_hz / divisor};
}

class DspCadence {
public:
  explicit DspCadence(SharcClockRatio ratio) : ratio_(ratio) {
    if (ratio.denominator == 0 || ratio.numerator < ratio.denominator) {
      throw std::invalid_argument("Invalid ARM to DSP clock ratio");
    }
  }

  [[nodiscard]] std::uint64_t advance(std::uint64_t dsp_cycles) {
    if (dsp_cycles > (std::numeric_limits<std::uint64_t>::max() - phase_) / ratio_.numerator) {
      throw std::overflow_error("DSP clock interval exceeds the board counter");
    }
    const auto elapsed = (dsp_cycles * ratio_.numerator) + phase_;
    phase_ = elapsed % ratio_.denominator;
    return elapsed / ratio_.denominator;
  }

  // A native window can retire this many core clocks by the board deadline.
  [[nodiscard]] std::uint64_t cycles_fitting(std::uint64_t board_cycles) const noexcept {
    const auto [numerator, denominator] = ratio_;
    const auto whole = (board_cycles / numerator) * denominator;
    // floor((clocks * numerator + phase) / denominator) <= board_cycles
    const auto remainder = ((board_cycles % numerator) * denominator) + denominator - 1 - phase_;
    const auto representable = (std::numeric_limits<std::uint64_t>::max() - phase_) / numerator;
    return std::min(whole + (remainder / numerator), representable);
  }

private:
  SharcClockRatio ratio_;
  std::uint64_t phase_{};
};

}
