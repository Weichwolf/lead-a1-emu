// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_pcg_internal.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1::pcg_detail {
namespace {

void require_mode(const SharcPcgState &state, unsigned int unit, unsigned int lane) {
  const auto flags = sync(state, unit);
  if ((flags & (lane == 0 ? 2U : 1U)) != 0) {
    throw std::runtime_error("PCG external trigger phase not qualified");
  }
  if (lane == 0) { return; }
  const auto div = divider(state, unit, lane);
  if (div <= 1) {
    if ((pulse(state, unit) & 1U) != 0) {
      throw std::runtime_error("PCG one-shot strobe phase not qualified");
    }
    return;
  }
  if (pulse(state, unit) >= div || phase(state, unit) > div) {
    throw std::runtime_error("PCG frame pulse/phase exceeds divider reference");
  }
  if (phase(state, unit) != 0 &&
      (!state.paired[unit] ||
       source(state, {.unit = unit, .lane = 0}) != source(state, {.unit = unit, .lane = 1}) ||
       div % (divider(state, unit, 0) > 1 ? divider(state, unit, 0) : 1U) != 0)) {
    throw std::runtime_error("PCG nonzero phase requires qualified synchronous pair");
  }
}

std::uint32_t high_cycles(const SharcPcgState &state, unsigned int unit, unsigned int lane) {
  return lane == 1 && pulse(state, unit) != 0 ? pulse(state, unit) : divider(state, unit, lane) / 2;
}

void update(SharcPcgState &state, unsigned int unit, unsigned int lane) {
  auto &runtime = state.lanes[unit][lane];
  const auto div = divider(state, unit, lane);
  if (!runtime.positioned) {
    runtime.positioned = true;
    runtime.position = lane == 0 ? 0U : phase(state, unit) % div;
    // Nonzero phase can truncate the first pulse. Do not invent its waveform;
    // publish only the first complete frame in the documented steady phase.
    runtime.full_frame = lane == 0 || runtime.position == 0;
  } else {
    runtime.position = (runtime.position + 1) % div;
    if (runtime.position == 0) { runtime.full_frame = true; }
  }
  if (!runtime.full_frame) {
    runtime.output.reset();
    return;
  }
  runtime.output = runtime.position < high_cycles(state, unit, lane);
}

std::optional<SharcPcg::SignalEdges> settled_signal(const SharcPcgState &state, Tap tap) {
  const auto input = source(state, tap);
  const auto initially_high = state.inputs[input];
  const auto &runtime = state.lanes[tap.unit][tap.lane];
  const auto div = divider(state, tap.unit, tap.lane);
  if (!enabled(state, tap.unit, tap.lane) || !initially_high || div <= 1 || runtime.startup != 0 ||
      runtime.lost_phase || !runtime.positioned || !runtime.full_frame || !runtime.output) {
    return {};
  }
  try {
    require_mode(state, tap.unit, tap.lane);
  } catch (const std::runtime_error &) { return {}; }
  const auto high = high_cycles(state, tap.unit, tap.lane);
  const bool current_high = runtime.position < high;
  if (*runtime.output != current_high) { return {}; }
  const auto rising = div - runtime.position;
  const auto falling = current_high ? high - runtime.position : rising + high;
  const auto half_period = [initially_high](std::uint32_t rises) {
    return (2 * rises) - 1 + std::uint32_t{*initially_high};
  };
  return SharcPcg::SignalEdges{.source = static_cast<SharcPcgInput>(input),
                               .first_rising = half_period(rising),
                               .first_falling = half_period(falling),
                               .spacing = 2 * div};
}

std::uint32_t quiet_limit(const SharcPcgState &state, Tap tap) {
  constexpr auto unlimited = std::numeric_limits<std::uint32_t>::max();
  if (!enabled(state, tap.unit, tap.lane)) {
    return state.lanes[tap.unit][tap.lane].stop_half_periods == 0 ? unlimited : 0;
  }
  const auto signals = settled_signal(state, tap);
  return signals ? std::min(signals->first_falling, signals->first_rising) - 1 : 0;
}

SharcPcg::SourceEdges source_limit(const SharcPcgState &state, SharcPcgInput input, bool stereo_a) {
  const auto index = static_cast<unsigned int>(input);
  const auto level = state.inputs[index];
  if (!level) { return {}; }
  auto count = std::numeric_limits<std::uint32_t>::max();
  for (auto unit = static_cast<unsigned int>(stereo_a); unit < units; ++unit) {
    for (unsigned int lane = 0; lane < lanes; ++lane) {
      const Tap tap{.unit = unit, .lane = lane};
      if (source(state, tap) == index) { count = std::min(count, quiet_limit(state, tap)); }
    }
  }
  return {.count = count, .initially_high = *level};
}

std::uint32_t rising_edges(SharcPcg::SourceEdges edges) {
  return (edges.count / 2) +
         static_cast<unsigned int>((edges.count & 1U) != 0 && !edges.initially_high);
}

bool advance_quiet_lane(SharcPcgState &state, Tap tap, SharcPcg::SourceEdges edges) {
  if (edges.count == 0) { return true; }
  if (edges.count > quiet_limit(state, tap)) { return false; }
  if (!enabled(state, tap.unit, tap.lane)) { return true; }
  state.lanes[tap.unit][tap.lane].position += rising_edges(edges);
  return true;
}

void age_lane_stop(SharcPcgState &state, Tap tap, std::uint32_t half_periods) {
  auto &runtime = state.lanes[tap.unit][tap.lane];
  if (runtime.stop_half_periods == 0) { return; }
  if (half_periods < runtime.stop_half_periods) {
    runtime.stop_half_periods -= half_periods;
    return;
  }
  runtime = {};
  state.active &= static_cast<std::uint8_t>(~mask(tap.unit, tap.lane));
}

bool advance_internal_lane(SharcPcgState &state, Tap tap, SharcPcg::SourceEdges edges) {
  if (edges.count == 0) { return true; }
  if (!enabled(state, tap.unit, tap.lane)) {
    age_lane_stop(state, tap, edges.count);
    return true;
  }
  auto &runtime = state.lanes[tap.unit][tap.lane];
  const auto div = divider(state, tap.unit, tap.lane);
  if (div <= 1 || runtime.lost_phase) { return false; }
  require_mode(state, tap.unit, tap.lane);
  auto rises = rising_edges(edges);
  if (rises == 0 || rises < runtime.startup) {
    runtime.startup -= rises;
    return true;
  }
  if (!runtime.positioned) {
    rises -= runtime.startup;
    runtime.startup = 0;
    update(state, tap.unit, tap.lane);
  }
  runtime.full_frame |= rises >= div - runtime.position;
  runtime.position = (runtime.position + (rises % div)) % div;
  if (runtime.full_frame) {
    runtime.output = runtime.position < high_cycles(state, tap.unit, tap.lane);
  }
  return true;
}

void advance_stereo_a(SharcPcgState &state, SharcPcg::SourceEdges clkin) {
  for (unsigned int lane = 0; lane < lanes; ++lane) {
    auto &runtime = state.lanes[0][lane];
    runtime.position = (runtime.position + rising_edges(clkin)) % divider(state, 0, lane);
    runtime.output = runtime.position < high_cycles(state, 0, lane);
  }
}

}

void edge(SharcPcgState &state,
          unsigned int unit,
          unsigned int lane,
          std::optional<bool> before,
          std::optional<bool> after) {
  auto &runtime = state.lanes[unit][lane];
  if (!after) {
    runtime.lost_phase = true;
    runtime.positioned = false;
    runtime.output.reset();
    return;
  }
  const auto div = divider(state, unit, lane);
  const bool rising = before == false && after == true;
  if (!before) { runtime.lost_phase = true; }
  if (runtime.lost_phase && div > 1) {
    runtime.output.reset();
    return;
  }
  require_mode(state, unit, lane);
  if (runtime.startup != 0) {
    if (!rising) { return; }
    --runtime.startup;
    if (runtime.startup != 0) { return; }
  }
  if (div <= 1) {
    runtime.lost_phase = false;
    const bool inverted = lane == 1 && (pulse(state, unit) & 2U) != 0;
    runtime.output = *after != inverted;
  } else if (rising) {
    update(state, unit, lane);
  }
}

}

namespace lead_a1 {
std::optional<SharcStereoClockPhase> SharcPcg::stereo_a_phase() const {
  idle();
  require_clock();
  using namespace pcg_detail;
  constexpr unsigned int clock_divider = 4;
  const auto frame_phase = phase(current_, 0);
  if (!current_.paired[0] || !enabled(current_, 0, 0) || !enabled(current_, 0, 1) ||
      source(current_, {.unit = 0, .lane = 0}) != 0 ||
      source(current_, {.unit = 0, .lane = 1}) != 0 || divider(current_, 0, 0) != clock_divider ||
      divider(current_, 0, 1) != SharcStereoClockPhase::period ||
      frame_phase > SharcStereoClockPhase::period || sync(current_, 0) != 0 ||
      high_cycles(current_, 0, 1) != SharcStereoClockPhase::source_cycles_per_word) {
    return {};
  }
  const auto &[clock, frame] = current_.lanes[0];
  const auto offset = frame_phase % clock_divider;
  if (!clock.positioned || !frame.positioned || !clock.full_frame || !frame.full_frame ||
      (clock.position + offset) % clock_divider != frame.position % clock_divider) {
    return {};
  }
  return SharcStereoClockPhase{.position = frame.position, .first_sample_offset = offset};
}

std::optional<SharcTdmDividerPhase> SharcPcg::tdm_b_phase() const {
  idle();
  require_clock();
  using namespace pcg_detail;
  constexpr auto unit = 1U;
  if (!current_.paired[unit] || !enabled(current_, unit, 0) || !enabled(current_, unit, 1) ||
      source(current_, {.unit = unit, .lane = 0}) !=
          static_cast<unsigned int>(SharcPcgInput::pclk) ||
      source(current_, {.unit = unit, .lane = 1}) !=
          static_cast<unsigned int>(SharcPcgInput::clkin) ||
      divider(current_, unit, 0) != SharcTdmDividerPhase::pclk_cycles_per_bit ||
      divider(current_, unit, 1) != SharcTdmDividerPhase::clkin_cycles_per_frame ||
      phase(current_, unit) != 0 || sync(current_, unit) != 4 ||
      high_cycles(current_, unit, 1) != 1) {
    return {};
  }
  const auto &[clock, frame] = current_.lanes[unit];
  if (!clock.positioned || !frame.positioned || !clock.full_frame || !frame.full_frame) {
    return {};
  }
  return SharcTdmDividerPhase{.clock_position = clock.position, .frame_position = frame.position};
}

SharcPcg::SourceLimits SharcPcg::quiet_limits(bool stereo_a) const {
  idle();
  require_clock();
  return {.pclk = pcg_detail::source_limit(current_, SharcPcgInput::pclk, stereo_a),
          .clkin = pcg_detail::source_limit(current_, SharcPcgInput::clkin, stereo_a)};
}

std::optional<SharcPcg::SignalEdges> SharcPcg::settled_edges(unsigned int unit, bool frame) const {
  idle();
  require_clock();
  if (unit >= pcg_detail::units) { throw std::invalid_argument("Invalid PCG unit"); }
  return pcg_detail::settled_signal(current_,
                                    {.unit = unit, .lane = static_cast<unsigned int>(frame)});
}

bool SharcPcg::advance_quiet(SourceEdges pclk, SourceEdges clkin, bool stereo_a) {
  return advance_sources(pclk, clkin, stereo_a ? Advance::stereo_a : Advance::quiet);
}

bool SharcPcg::advance_internal(SourceEdges pclk, SourceEdges clkin) {
  return advance_sources(pclk, clkin, Advance::internal);
}

bool SharcPcg::advance_lanes(SharcPcgState &state,
                             SourceEdges pclk,
                             SourceEdges clkin,
                             Advance mode) {
  constexpr auto pclk_index = static_cast<unsigned int>(SharcPcgInput::pclk);
  constexpr auto clkin_index = static_cast<unsigned int>(SharcPcgInput::clkin);
  const auto advance = [&](pcg_detail::Tap tap, SourceEdges edges) {
    return mode == Advance::internal ? pcg_detail::advance_internal_lane(state, tap, edges)
                                     : pcg_detail::advance_quiet_lane(state, tap, edges);
  };
  const auto first = static_cast<unsigned int>(mode == Advance::stereo_a);
  for (auto unit = first; unit < pcg_detail::units; ++unit) {
    for (unsigned int lane = 0; lane < pcg_detail::lanes; ++lane) {
      const pcg_detail::Tap tap{.unit = unit, .lane = lane};
      const auto source = pcg_detail::source(state, tap);
      if (source != pclk_index && source != clkin_index) { continue; }
      const auto edges = source == pclk_index ? pclk : clkin;
      if (!advance(tap, edges)) { return false; }
    }
  }
  return true;
}

bool SharcPcg::advance_sources(SourceEdges pclk, SourceEdges clkin, Advance mode) {
  idle();
  require_clock();
  constexpr auto pclk_index = static_cast<unsigned int>(SharcPcgInput::pclk);
  constexpr auto clkin_index = static_cast<unsigned int>(SharcPcgInput::clkin);
  if ((pclk.count != 0 && current_.inputs[pclk_index] != pclk.initially_high) ||
      (clkin.count != 0 && current_.inputs[clkin_index] != clkin.initially_high) ||
      (mode == Advance::stereo_a && !stereo_a_phase())) {
    return false;
  }
  auto next = current_;
  if (next.active != 0 && !advance_lanes(next, pclk, clkin, mode)) { return false; }
  if (mode == Advance::stereo_a) { pcg_detail::advance_stereo_a(next, clkin); }
  if ((pclk.count & 1U) != 0) { next.inputs[pclk_index] = !pclk.initially_high; }
  if ((clkin.count & 1U) != 0) { next.inputs[clkin_index] = !clkin.initially_high; }
  current_ = next;
  return true;
}
}
