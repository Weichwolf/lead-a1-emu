// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/midi_serial.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

struct MidiClockAnchor {
  std::uint64_t jack_frame;
  std::uint64_t arm_cycle;
  std::uint32_t sample_rate;
  std::uint32_t arm_cycles_per_second;
};

// Convert at the owner boundary. Integer deadlines round up to avoid early input.
[[nodiscard]] std::optional<MidiSerialTiming> midi_timing(MidiClockAnchor anchor,
                                                          std::uint64_t jack_event_frame) noexcept;

}
