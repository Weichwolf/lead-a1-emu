// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <span>

namespace lead_a1 {

struct MidiSerialTiming {
  std::uint64_t start;
  std::uint64_t cycles_per_byte;
};

struct MidiSerialByte {
  std::uint64_t completed_at{};
  std::uint8_t value{};
  bool operator==(const MidiSerialByte &) const = default;
};

// The owner queues host bytes at board timestamps and retires each UART word
// at its stop-bit boundary. Packets that arrive together share one serial wire.
class MidiSerial {
public:
  void enqueue(MidiSerialTiming timing, std::span<const std::uint8_t> bytes);
  [[nodiscard]] std::optional<MidiSerialByte> next() const;
  void retire(std::uint64_t timestamp);

private:
  std::deque<MidiSerialByte> pending_;
  std::uint64_t last_completion_{};
};

}
