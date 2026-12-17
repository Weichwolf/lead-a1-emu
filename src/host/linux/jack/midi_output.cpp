// SPDX-License-Identifier: GPL-3.0-only
#include "host/linux/jack/midi_output.hpp"

#include <cstdint>
#include <span>

namespace lead_a1 {
namespace {

constexpr std::uint8_t status_bit = 0x80;
constexpr std::uint8_t program_change = 0xc0;
constexpr std::uint8_t channel_pressure = 0xd0;
constexpr std::uint8_t sysex_begin = 0xf0;
constexpr std::uint8_t time_code = 0xf1;
constexpr std::uint8_t song_position = 0xf2;
constexpr std::uint8_t song_select = 0xf3;
constexpr std::uint8_t tune_request = 0xf6;
constexpr std::uint8_t sysex_end = 0xf7;
constexpr std::uint8_t first_realtime = 0xf8;

std::uint8_t message_size(std::uint8_t status) noexcept {
  constexpr std::uint8_t type_mask = 0xf0;
  switch (status & type_mask) {
    case program_change:
    case channel_pressure: return 2;
    case sysex_begin:
      switch (status) {
        case sysex_begin: return 0;
        case time_code:
        case song_select: return 2;
        case song_position: return 3;
        case tune_request:
        case sysex_end: return 1;
        default: return 0;
      }
    default: return 3;
  }
}

}

MidiOutputMessage MidiOutput::finish() noexcept {
  const MidiOutputMessage result{.bytes = std::span(packet_).first(size_)};
  size_ = 0;
  sysex_ = false;
  return result;
}

MidiOutputMessage MidiOutput::append(std::uint8_t byte) noexcept {
  if (size_ == packet_.size()) { return {.bytes = {}, .malformed = true}; }
  packet_[size_++] = byte;
  const bool complete = sysex_ ? byte == sysex_end : size_ == expected_;
  return complete ? finish() : MidiOutputMessage{};
}

MidiOutputMessage MidiOutput::begin(std::uint8_t status) noexcept {
  size_ = 0;
  sysex_ = status == sysex_begin;
  expected_ = message_size(status);
  if (!sysex_ && expected_ == 0) { return {.bytes = {}, .malformed = true}; }
  running_status_ = status < sysex_begin ? status : 0;
  return append(status);
}

MidiOutputMessage MidiOutput::push(std::uint8_t byte) noexcept {
  if (byte >= first_realtime) {
    realtime_ = byte;
    return {.bytes = std::span(&realtime_, 1)};
  }
  if (sysex_ && byte == sysex_end) { return append(byte); }
  if (byte >= status_bit) { return begin(byte); }
  if (size_ == 0) {
    if (running_status_ == 0) { return {.bytes = {}, .malformed = true}; }
    packet_[size_++] = running_status_;
  }
  return append(byte);
}

}
