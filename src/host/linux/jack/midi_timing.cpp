// SPDX-License-Identifier: GPL-3.0-only
#include "host/linux/jack/midi_timing.hpp"

#include "vi/board/midi_serial.hpp"

#include <cstdint>
#include <limits>
#include <optional>

namespace lead_a1 {
namespace {

constexpr std::uint64_t midi_baud = 31'250;
constexpr std::uint64_t midi_frame_bits = 10;

std::uint64_t round_up(std::uint64_t value, std::uint64_t units) noexcept {
  return (value / units) + static_cast<std::uint64_t>(value % units != 0);
}

}

std::optional<MidiSerialTiming> midi_timing(MidiClockAnchor anchor,
                                            std::uint64_t jack_event_frame) noexcept {
  if (jack_event_frame < anchor.jack_frame || anchor.sample_rate == 0 ||
      anchor.arm_cycles_per_second == 0) {
    return {};
  }
  const auto elapsed = jack_event_frame - anchor.jack_frame;
  const auto seconds = elapsed / anchor.sample_rate;
  const auto remainder = elapsed % anchor.sample_rate;
  const auto subsecond = round_up(remainder * anchor.arm_cycles_per_second, anchor.sample_rate);
  const auto byte_cycles = round_up(anchor.arm_cycles_per_second * midi_frame_bits, midi_baud);
  const auto capacity = std::numeric_limits<std::uint64_t>::max() - anchor.arm_cycle;
  if (subsecond > capacity || seconds > (capacity - subsecond) / anchor.arm_cycles_per_second) {
    return {};
  }
  const auto start = anchor.arm_cycle + (seconds * anchor.arm_cycles_per_second) + subsecond;
  if (byte_cycles > std::numeric_limits<std::uint64_t>::max() - start) { return {}; }
  return MidiSerialTiming{.start = start, .cycles_per_byte = byte_cycles};
}

}
