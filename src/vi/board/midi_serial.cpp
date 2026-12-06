// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/midi_serial.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>

namespace lead_a1 {

void MidiSerial::enqueue(MidiSerialTiming timing, std::span<const std::uint8_t> bytes) {
  const auto [start, cycles_per_byte] = timing;
  if (bytes.empty()) { return; }
  auto time = std::max(start, last_completion_);
  if (cycles_per_byte == 0 ||
      bytes.size() > (std::numeric_limits<std::uint64_t>::max() - time) / cycles_per_byte) {
    throw std::invalid_argument("Invalid MIDI serial frame duration");
  }
  std::size_t added{};
  try {
    for (auto byte : bytes) {
      time += cycles_per_byte;
      pending_.push_back({.completed_at = time, .value = byte});
      ++added;
    }
  } catch (...) {
    for (std::size_t count = 0; count < added; ++count) { pending_.pop_back(); }
    throw;
  }
  last_completion_ = time;
}

std::optional<MidiSerialByte> MidiSerial::next() const {
  if (pending_.empty()) { return {}; }
  return pending_.front();
}

void MidiSerial::retire(std::uint64_t timestamp) {
  if (pending_.empty() || timestamp != pending_.front().completed_at) {
    throw std::logic_error("MIDI serial byte retired outside its deadline");
  }
  pending_.pop_front();
}

}
