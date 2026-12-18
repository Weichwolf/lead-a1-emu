// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace lead_a1 {

class SharcSourceClock {
public:
  explicit SharcSourceClock(SharcClockRatio ratio) : ratio_(ratio) {
    if (ratio.denominator == 0 || step() > ratio.numerator) {
      throw std::invalid_argument("SHARC PCG source requires at most one CLKIN edge per CCLK");
    }
  }

  void advance(SharcPcg &pcg, bool enabled) {
    pclk_ = !pclk_;
    phase_ += step();
    const bool input_edge = phase_ >= ratio_.numerator;
    if (input_edge) {
      phase_ -= ratio_.numerator;
      clkin_ = !clkin_;
    }
    if (!enabled) { return; }
    pcg.tick_source(SharcPcgInput::pclk, pclk_);
    if (input_edge) { pcg.tick_source(SharcPcgInput::clkin, clkin_); }
  }

  [[nodiscard]] std::uint32_t quiet_cycles(const SharcPcg &pcg) const {
    return quiet_cycles(pcg.quiet_limits());
  }

  // Serial exchange samples the current outputs before ticking the sources.
  // A settled source may therefore cross its first edge after the last sample.
  [[nodiscard]] std::uint32_t repeatable_samples(const SharcPcg &pcg) const {
    const auto limits = pcg.quiet_limits();
    const auto quiet = quiet_cycles(limits);
    if (quiet == 0 || quiet == std::numeric_limits<std::uint32_t>::max() ||
        limits.clkin.count == 0 || limits.clkin.initially_high != clkin_) {
      return quiet;
    }
    return quiet + 1;
  }

  [[nodiscard]] bool advance_quiet(SharcPcg &pcg, std::uint32_t cycles) {
    const auto elapsed = phase_ + (std::uint64_t{cycles} * step());
    const auto inputs = static_cast<std::uint32_t>(elapsed / ratio_.numerator);
    if (!pcg.advance_quiet({.count = cycles, .initially_high = pclk_},
                           {.count = inputs, .initially_high = clkin_})) {
      return false;
    }
    phase_ = elapsed % ratio_.numerator;
    if ((cycles & 1U) != 0) { pclk_ = !pclk_; }
    if ((inputs & 1U) != 0) { clkin_ = !clkin_; }
    return true;
  }

  [[nodiscard]] bool advance_after_samples(SharcPcg &pcg, std::uint32_t samples) {
    if (samples == 0 || advance_quiet(pcg, samples)) { return true; }
    if (samples > repeatable_samples(pcg) || !advance_quiet(pcg, samples - 1)) { return false; }
    advance(pcg, true);
    return true;
  }

  bool operator==(const SharcSourceClock &) const = default;

private:
  [[nodiscard]] std::uint32_t quiet_cycles(SharcPcg::SourceLimits limits) const {
    if (limits.pclk.initially_high != pclk_) { return 0; }
    const auto input_edges = limits.clkin.initially_high == clkin_ ? limits.clkin.count : 0;
    // A prefix with no CLKIN edge remains available if the gate left PCG out of phase.
    const auto last_phase = ((std::uint64_t{input_edges} + 1) * ratio_.numerator) - 1;
    return static_cast<std::uint32_t>(
        std::min(std::uint64_t{limits.pclk.count}, (last_phase - phase_) / step()));
  }

  [[nodiscard]] std::uint64_t step() const { return 2 * std::uint64_t{ratio_.denominator}; }

  SharcClockRatio ratio_;
  std::uint64_t phase_{};
  bool clkin_{};
  bool pclk_{};
};

}
