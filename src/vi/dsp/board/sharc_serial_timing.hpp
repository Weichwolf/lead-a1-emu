// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/board/sharc_source_clock.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

struct SharcSerialWordBoundary {
  std::uint32_t transmit_start;
  std::uint32_t receive_start;
  std::uint32_t complete;
};

// Sample offsets are relative to the observed start of the frame.
[[nodiscard]] inline std::optional<SharcSerialWordBoundary>
sharc_serial_word_boundary(const SharcSourceClock &source,
                           const SharcPcg::SignalEdges &clock,
                           std::uint32_t next_frame,
                           bool rising_sample,
                           std::uint32_t words_in_frame,
                           std::uint32_t slot,
                           bool samples_at_anchor = false) {
  constexpr std::uint32_t word_bits = 32;
  constexpr std::uint32_t max_slots = 128;
  if (next_frame == 0 || words_in_frame > max_slots || slot >= words_in_frame) { return {}; }
  const auto samples = source.samples_of(clock, rising_sample, next_frame);
  const auto anchor_sample = static_cast<std::uint32_t>(samples_at_anchor);
  if (!samples || *samples + anchor_sample != words_in_frame * word_bits) { return {}; }
  const auto first = slot * word_bits;
  const auto receive = first == 0 && samples_at_anchor
                           ? std::optional<std::uint64_t>{0}
                           : source.sample_of(clock, rising_sample, first - anchor_sample);
  const auto complete =
      source.sample_of(clock, rising_sample, (first + word_bits - 1) - anchor_sample);
  if (!receive || !complete || *complete >= next_frame) { return {}; }
  std::uint64_t transmit{};
  if (slot != 0) {
    const auto previous = source.sample_of(clock, rising_sample, (first - 1) - anchor_sample);
    if (!previous || *previous >= *receive) { return {}; }
    const auto driven =
        source.samples_of(clock, !rising_sample, static_cast<std::uint32_t>(*previous) + 1);
    if (!driven) { return {}; }
    const auto edge = source.sample_of(clock, !rising_sample, *driven);
    if (!edge || *edge >= *receive) { return {}; }
    transmit = *edge;
  }
  return SharcSerialWordBoundary{.transmit_start = static_cast<std::uint32_t>(transmit),
                                 .receive_start = static_cast<std::uint32_t>(*receive),
                                 .complete = static_cast<std::uint32_t>(*complete)};
}

}
