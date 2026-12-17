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

std::uint32_t quiet_limit(const SharcPcgState &state, Tap tap, bool initially_high) {
  constexpr auto unlimited = std::numeric_limits<std::uint32_t>::max();
  const auto &runtime = state.lanes[tap.unit][tap.lane];
  if (!enabled(state, tap.unit, tap.lane)) {
    return runtime.stop_half_periods == 0 ? unlimited : 0;
  }
  const auto div = divider(state, tap.unit, tap.lane);
  if (div <= 1 || runtime.startup != 0 || runtime.lost_phase || !runtime.positioned ||
      !runtime.full_frame || !runtime.output) {
    return 0;
  }
  try {
    require_mode(state, tap.unit, tap.lane);
  } catch (const std::runtime_error &) { return 0; }
  const auto high = high_cycles(state, tap.unit, tap.lane);
  const bool current_high = runtime.position < high;
  if (*runtime.output != current_high) { return 0; }
  const auto rises_before_change = (current_high ? high : div) - runtime.position - 1;
  return (2 * rises_before_change) + std::uint32_t{initially_high};
}

SharcPcg::SourceEdges source_limit(const SharcPcgState &state, SharcPcgInput input) {
  const auto index = static_cast<unsigned int>(input);
  const auto level = state.inputs[index];
  if (!level) { return {}; }
  auto count = std::numeric_limits<std::uint32_t>::max();
  for (unsigned int unit = 0; unit < units; ++unit) {
    for (unsigned int lane = 0; lane < lanes; ++lane) {
      const Tap tap{.unit = unit, .lane = lane};
      if (source(state, tap) == index) { count = std::min(count, quiet_limit(state, tap, *level)); }
    }
  }
  return {.count = count, .initially_high = *level};
}

bool advance_lane(SharcPcgState &state, Tap tap, SharcPcg::SourceEdges edges) {
  if (edges.count == 0) { return true; }
  if (edges.count > quiet_limit(state, tap, edges.initially_high)) { return false; }
  if (!enabled(state, tap.unit, tap.lane)) { return true; }
  const auto rises = (edges.count / 2) +
                     static_cast<unsigned int>((edges.count & 1U) != 0 && !edges.initially_high);
  state.lanes[tap.unit][tap.lane].position += rises;
  return true;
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
SharcPcg::SourceLimits SharcPcg::quiet_limits() const {
  idle();
  require_clock();
  return {.pclk = pcg_detail::source_limit(current_, SharcPcgInput::pclk),
          .clkin = pcg_detail::source_limit(current_, SharcPcgInput::clkin)};
}

bool SharcPcg::advance_quiet(SourceEdges pclk, SourceEdges clkin) {
  idle();
  require_clock();
  constexpr auto pclk_index = static_cast<unsigned int>(SharcPcgInput::pclk);
  constexpr auto clkin_index = static_cast<unsigned int>(SharcPcgInput::clkin);
  if ((pclk.count != 0 && current_.inputs[pclk_index] != pclk.initially_high) ||
      (clkin.count != 0 && current_.inputs[clkin_index] != clkin.initially_high)) {
    return false;
  }
  auto next = current_;
  if (next.active != 0) {
    for (unsigned int unit = 0; unit < pcg_detail::units; ++unit) {
      for (unsigned int lane = 0; lane < pcg_detail::lanes; ++lane) {
        const pcg_detail::Tap tap{.unit = unit, .lane = lane};
        const auto source = pcg_detail::source(next, tap);
        if (source == pclk_index && !pcg_detail::advance_lane(next, tap, pclk)) { return false; }
        if (source == clkin_index && !pcg_detail::advance_lane(next, tap, clkin)) { return false; }
      }
    }
  }
  if ((pclk.count & 1U) != 0) { next.inputs[pclk_index] = !pclk.initially_high; }
  if ((clkin.count & 1U) != 0) { next.inputs[clkin_index] = !clkin.initially_high; }
  current_ = next;
  return true;
}
}
