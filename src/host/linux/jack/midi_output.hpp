// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace lead_a1 {

inline constexpr std::size_t jack_midi_packet_capacity = 4096;

struct MidiOutputMessage {
  std::span<const std::uint8_t> bytes;
  bool malformed{};
};

// One VM owner presents each transmitted UART byte. Complete JACK events
// include the channel status and separate realtime from the current message.
class MidiOutput {
public:
  [[nodiscard]] MidiOutputMessage push(std::uint8_t byte) noexcept;

private:
  [[nodiscard]] MidiOutputMessage begin(std::uint8_t status) noexcept;
  [[nodiscard]] MidiOutputMessage append(std::uint8_t byte) noexcept;
  [[nodiscard]] MidiOutputMessage finish() noexcept;

  std::array<std::uint8_t, jack_midi_packet_capacity> packet_{};
  std::size_t size_{};
  std::uint8_t expected_{};
  std::uint8_t running_status_{};
  std::uint8_t realtime_{};
  bool sysex_{};
};

}
