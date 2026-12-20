// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {

struct SharcTdmClockPhase {
  static constexpr unsigned int clocks_per_clkin = 18;
  static constexpr unsigned int clocks_per_bit = 2 * SharcTdmDividerPhase::pclk_cycles_per_bit;
  static constexpr unsigned int clocks_per_word = clocks_per_bit * 32;
  static constexpr unsigned int clocks_per_frame =
      clocks_per_clkin * SharcTdmDividerPhase::clkin_cycles_per_frame;
  unsigned int frame_clock;
  unsigned int bit_clock;
};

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

  [[nodiscard]] std::optional<SharcTdmClockPhase> tdm_b_phase(const SharcPcg &pcg) const {
    using Phase = SharcTdmClockPhase;
    if (ratio_.numerator != Phase::clocks_per_clkin * std::uint64_t{ratio_.denominator}) {
      return {};
    }
    const auto phase = pcg.tdm_b_phase();
    if (!phase) { return {}; }
    const auto since_clkin =
        static_cast<unsigned int>(phase_ / step()) + (clkin_ ? 0U : Phase::clocks_per_clkin / 2);
    return Phase{.frame_clock = (phase->frame_position * Phase::clocks_per_clkin) + since_clkin,
                 .bit_clock = (phase->clock_position * 2) + static_cast<unsigned int>(!pclk_)};
  }

  // Serial exchange samples the current outputs before ticking the sources.
  // A settled source may therefore cross its first edge after the last sample.
  [[nodiscard]] std::uint32_t repeatable_samples(const SharcPcg &pcg, bool stereo_a = false) const {
    const auto limits = pcg.quiet_limits(stereo_a);
    const auto quiet = quiet_cycles(limits);
    if (quiet == 0 || quiet == std::numeric_limits<std::uint32_t>::max() ||
        limits.clkin.count == 0 || limits.clkin.initially_high != clkin_) {
      return quiet;
    }
    return quiet + 1;
  }

  // Serial work observes the divider position before the source is advanced.
  // This many samples leave the target rising edge for the next dispatch.
  [[nodiscard]] std::uint32_t samples_before_clkin_rise(std::uint16_t rises) const {
    if (rises == 0) { return 0; }
    const auto edges = (2 * std::uint64_t{rises}) - static_cast<unsigned int>(!clkin_);
    const auto cycles = ((edges * ratio_.numerator) - phase_ + step() - 1) / step();
    return static_cast<std::uint32_t>(
        std::min(cycles, std::uint64_t{std::numeric_limits<std::uint32_t>::max()}));
  }

  // Serial samples see the current PCG outputs before the next source tick.
  // A projected edge is therefore visible after this many whole CCLKs.
  [[nodiscard]] std::optional<std::uint64_t> sample_with_edge(SharcPcgInput input,
                                                              std::uint64_t edge) const {
    if (edge == 0) { return {}; }
    if (input == SharcPcgInput::pclk) { return edge; }
    if (input != SharcPcgInput::clkin) { return {}; }
    if (edge > std::numeric_limits<std::uint64_t>::max() / ratio_.numerator) { return {}; }
    const auto needed = (edge * ratio_.numerator) - phase_;
    return (needed / step()) + static_cast<std::uint64_t>((needed % step()) != 0);
  }

  // Count one polarity of an already routed waveform in a CCLK interval.
  // Samples are taken before the source advances on each CCLK.
  [[nodiscard]] std::optional<std::uint32_t>
  samples_of(const SharcPcg::SignalEdges &wave, bool rising, std::uint32_t clocks) const {
    if (wave.source != SharcPcgInput::pclk && wave.source != SharcPcgInput::clkin) { return {}; }
    const auto first = rising ? wave.first_rising : wave.first_falling;
    if (first == 0 || wave.spacing == 0) { return {}; }
    if (clocks == 0) { return 0; }
    const auto steps = clocks - 1;
    const auto supplied = wave.source == SharcPcgInput::pclk
                              ? steps
                              : static_cast<std::uint32_t>(
                                    (phase_ + (std::uint64_t{steps} * step())) / ratio_.numerator);
    if (supplied < first) { return 0; }
    const auto periods = (supplied - first) / wave.spacing;
    const auto edge = first + (periods * wave.spacing);
    const auto last = sample_with_edge(wave.source, edge);
    if (!last || *last >= clocks) { return {}; }
    return periods + 1;
  }

  [[nodiscard]] std::optional<std::uint64_t>
  sample_of(const SharcPcg::SignalEdges &wave, bool rising, std::uint32_t index) const {
    const auto start = rising ? wave.first_rising : wave.first_falling;
    if (start == 0 || wave.spacing == 0) { return {}; }
    const auto edge = start + (std::uint64_t{index} * wave.spacing);
    return sample_with_edge(wave.source, edge);
  }

  [[nodiscard]] bool advance_quiet(SharcPcg &pcg, std::uint32_t cycles, bool stereo_a = false) {
    return advance_sources<&SharcPcg::advance_quiet>(pcg, cycles, stereo_a);
  }

  [[nodiscard]] bool advance_internal(SharcPcg &pcg, std::uint32_t cycles) {
    return advance_sources<&SharcPcg::advance_internal>(pcg, cycles);
  }

  [[nodiscard]] bool
  advance_after_samples(SharcPcg &pcg, std::uint32_t samples, bool stereo_a = false) {
    if (samples == 0 || advance_quiet(pcg, samples, stereo_a)) { return true; }
    if (samples > repeatable_samples(pcg, stereo_a) || !advance_quiet(pcg, samples - 1, stereo_a)) {
      return false;
    }
    advance(pcg, true);
    return true;
  }

  bool operator==(const SharcSourceClock &) const = default;

private:
  template <auto advance_pcg, typename... Options>
  [[nodiscard]] bool advance_sources(SharcPcg &pcg, std::uint32_t cycles, Options... options) {
    const auto elapsed = phase_ + (std::uint64_t{cycles} * step());
    const auto inputs = static_cast<std::uint32_t>(elapsed / ratio_.numerator);
    if (!(pcg.*advance_pcg)({.count = cycles, .initially_high = pclk_},
                            {.count = inputs, .initially_high = clkin_},
                            options...)) {
      return false;
    }
    phase_ = elapsed % ratio_.numerator;
    if ((cycles & 1U) != 0) { pclk_ = !pclk_; }
    if ((inputs & 1U) != 0) { clkin_ = !clkin_; }
    return true;
  }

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
