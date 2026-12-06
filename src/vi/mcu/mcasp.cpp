// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/mcasp.hpp"

#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t pin_function = 0x10;
constexpr std::uint32_t pin_direction = 0x14;
constexpr std::uint32_t pin_input = 0x1c;
constexpr std::uint32_t clock_pin = 1U << 26;
constexpr std::uint32_t receive_clock_pin = 1U << 27;
constexpr std::uint32_t valid_pins = 0xfe00ffff;
constexpr std::uint32_t global_control = 0x44;
constexpr std::uint32_t receive_control_mask = 0x1f;
constexpr std::uint32_t transmit_control_mask = 0x1f00;
constexpr std::uint32_t receive_clocks = 0x03;
constexpr std::uint32_t transmit_clocks = 0x0300;
constexpr std::uint32_t receive_serializer = 0x04;
constexpr std::uint32_t transmit_serializer = 0x0400;
constexpr std::uint32_t startup_reset_mask =
    receive_clocks | transmit_clocks | receive_serializer | transmit_serializer;
constexpr std::uint32_t internal_bit_clock = 1U << 5;
constexpr std::uint32_t asynchronous_clocks = 1U << 6;
constexpr unsigned int bit_clock_control_index = 3;
constexpr std::uint32_t write_fifo = 0x1010;
constexpr std::uint32_t write_fifo_level = 0x1014;
constexpr std::uint32_t read_fifo = 0x1018;
constexpr std::uint32_t data_port = 0x2000;
constexpr std::uint32_t fifo_config_mask = 0x1ffff;
constexpr std::uint32_t fifo_counts_mask = 0xffff;
constexpr std::uint32_t fifo_count_mask = 0xff;
constexpr unsigned int fifo_event_shift = 8;
constexpr std::uint32_t fifo_enable = 1U << 16;
constexpr unsigned int word_bytes = 4;
constexpr std::uint32_t receive_global_control = 0x60;
constexpr std::uint32_t transmit_global_control = 0xa0;
constexpr std::uint32_t receive_format_base = 0x64;
constexpr std::uint32_t transmit_format_base = 0xa4;
constexpr std::uint32_t receive_status = 0x80;
constexpr std::uint32_t transmit_status = 0xc0;
constexpr std::uint32_t status_clear_bits = 0xf7;
constexpr std::uint32_t status_error_bits = 0x87;
constexpr std::uint32_t status_error = 0x100;
constexpr std::uint32_t status_data_ready = 0x20;
constexpr std::uint32_t serializer_base = 0x180;
constexpr std::uint32_t serializer_limit = 0x1c0;
constexpr std::uint32_t serializer_control_mask = 0xf;
constexpr std::uint32_t serializer_mode_mask = 0x3;
constexpr std::uint32_t serializer_transmit = 1;
constexpr std::uint32_t serializer_receive = 2;
constexpr std::uint32_t transmit_buffer_ready = 0x10;
constexpr std::uint32_t all_word_bits = std::numeric_limits<std::uint32_t>::max();
constexpr std::uint32_t interrupt_mask = 0xbf;
constexpr std::array receive_masks{
    all_word_bits, 0x3ffffU, 0xff93U, 0xbfU, 0xcfffU, all_word_bits, interrupt_mask};
constexpr std::array transmit_masks{
    all_word_bits, 0x3ffffU, 0xff93U, 0xffU, 0xcfffU, all_word_bits, interrupt_mask};

bool contains(std::uint32_t address, std::uint32_t base, std::size_t registers) noexcept {
  return address >= base && (address - base) % word_bytes == 0 &&
         (address - base) / word_bytes < registers;
}

std::optional<std::size_t> serializer_at(std::uint32_t address) noexcept {
  if (address >= serializer_base && address < serializer_limit && address % word_bytes == 0) {
    return (address - serializer_base) / word_bytes;
  }
  return {};
}

std::uint32_t control_mask(std::uint32_t address) noexcept {
  switch (address) {
    case global_control: return receive_control_mask | transmit_control_mask;
    case receive_global_control: return receive_control_mask;
    case transmit_global_control: return transmit_control_mask;
    default: return 0;
  }
}

bool one_serializer(const std::array<std::uint32_t, 16> &serializers, std::uint32_t mode) {
  return std::ranges::count_if(serializers, [mode](std::uint32_t control) {
           return (control & serializer_mode_mask) == mode;
         }) == 1;
}

std::uint32_t status_readback(std::uint32_t flags) noexcept {
  return flags | ((flags & status_error_bits) != 0 ? status_error : 0);
}

}

void Mcasp::sample_aclkx(std::optional<bool> input) noexcept {
  const bool rising = clock_ == false && input == true;
  clock_ = input;
  if (!input) { return; }
  if ((latched_control_ & transmit_serializer) != 0 && !current_.transmit_buffer &&
      current_.transmit_level != 0) {
    current_.transmit_buffer = current_.transmit_words[current_.transmit_head];
    current_.transmit_head = (current_.transmit_head + 1) % current_.transmit_words.size();
    --current_.transmit_level;
    current_.transmit_status &= ~status_data_ready;
  }
  if (latched_control_ == current_.requested_control) { return; }
  if (current_.sync_edges != 0) {
    if (rising) { --current_.sync_edges; }
    return;
  }
  if (--current_.sync_ticks == 0) {
    if (((latched_control_ ^ current_.requested_control) & transmit_serializer) != 0) {
      current_.transmit_buffer.reset();
      current_.transmit_status =
          (current_.transmit_status & ~status_data_ready) |
          ((current_.requested_control & transmit_serializer) != 0 ? status_data_ready : 0);
    }
    latched_control_ = current_.requested_control;
  }
}

std::uint64_t Mcasp::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid McASP register width"); }
  const auto &state = pending_ ? *pending_ : current_;
  if (contains(access.address, receive_format_base, receive_masks.size())) {
    return state.receive_format[(access.address - receive_format_base) / word_bytes];
  }
  if (contains(access.address, transmit_format_base, transmit_masks.size())) {
    return state.transmit_format[(access.address - transmit_format_base) / word_bytes];
  }
  if (const auto index = serializer_at(access.address)) {
    const auto control = state.serializers[*index];
    const bool ready = (control & serializer_mode_mask) == serializer_transmit &&
                       (latched_control_ & transmit_serializer) != 0 && !state.transmit_buffer;
    return control | (ready ? transmit_buffer_ready : 0);
  }

  switch (access.address) {
    case pin_function: return state.pin_function;
    case pin_direction: return state.pin_direction;
    case pin_input:
      if (!clock_ || state.pin_function != clock_pin || state.pin_direction != 0) {
        throw std::runtime_error("McASP pin sample requires the supplied ACLKX GPIO input");
      }
      // The startup profile supplies low levels on the unused pins.
      return *clock_ ? clock_pin : 0;
    case global_control: return latched_control_;
    case receive_global_control:
    case transmit_global_control: return state.requested_control & control_mask(access.address);
    case receive_status: return status_readback(state.receive_status);
    case transmit_status: return status_readback(state.transmit_status);
    case write_fifo: return state.write_fifo;
    case write_fifo_level: return state.transmit_level;
    case read_fifo: return state.read_fifo;
    default: throw std::runtime_error("Unsupported McASP register read");
  }
}

void Mcasp::request_reset(State &state, std::uint32_t requested) const {
  if ((requested & ~startup_reset_mask) != 0) {
    throw std::runtime_error("Unsupported McASP state machine or frame sync reset release");
  }
  const auto clock_configuration = state.transmit_format[bit_clock_control_index];
  if (requested != 0 && (!clock_ || (state.pin_direction & (clock_pin | receive_clock_pin)) != 0 ||
                         (state.pin_function & (clock_pin | receive_clock_pin)) != 0 ||
                         (clock_configuration & (internal_bit_clock | asynchronous_clocks)) != 0)) {
    throw std::runtime_error("McASP clock reset release requires a shared external bit clock");
  }
  if ((requested & receive_serializer) != 0 &&
      ((requested & receive_clocks) != receive_clocks ||
       (state.read_fifo & (fifo_enable | fifo_count_mask)) != (fifo_enable | 1) ||
       !one_serializer(state.serializers, serializer_receive))) {
    throw std::runtime_error("McASP receive reset release needs clocks and one FIFO serializer");
  }
  if ((requested & transmit_serializer) != 0 &&
      ((requested & transmit_clocks) != transmit_clocks ||
       (state.write_fifo & (fifo_enable | fifo_count_mask)) != (fifo_enable | 1) ||
       !one_serializer(state.serializers, serializer_transmit))) {
    throw std::runtime_error("McASP transmit reset release needs clocks and one FIFO serializer");
  }
  if (requested != state.requested_control) {
    // One serial board event per startup timebase tick. Model the clock
    // crossings as two rising bit-clock edges and two subsequent ticks.
    constexpr unsigned int serial_edges = 2;
    constexpr unsigned int board_ticks = 2;
    state.sync_edges = serial_edges;
    state.sync_ticks = board_ticks;
    state.requested_control = requested;
  }
}

void Mcasp::configure_fifo(State &state, bool transmitting, std::uint32_t value) {
  auto &configuration = transmitting ? state.write_fifo : state.read_fifo;
  const auto updated = value & fifo_config_mask;
  if ((updated & fifo_enable) != 0) {
    const auto words = updated & fifo_count_mask;
    const auto event_words = (updated >> fifo_event_shift) & fifo_count_mask;
    if (words == 0 || words > state.serializers.size() ||
        event_words > state.transmit_words.size() || event_words % words != 0 || event_words == 0 ||
        ((configuration & fifo_enable) != 0 &&
         ((configuration ^ updated) & fifo_counts_mask) != 0)) {
      throw std::runtime_error("Unsupported McASP enabled FIFO configuration");
    }
  } else if (transmitting) {
    state.transmit_head = 0;
    state.transmit_level = 0;
  }
  configuration = updated;
}

void Mcasp::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid McASP register width"); }
  auto &state = pending_ ? *pending_ : current_;
  if (const auto mask = control_mask(access.address); mask != 0) {
    const auto requested =
        (state.requested_control & ~mask) | (static_cast<std::uint32_t>(value) & mask);
    request_reset(state, requested);
    return;
  }
  if (access.address == receive_status || access.address == transmit_status) {
    auto &status = access.address == receive_status ? state.receive_status : state.transmit_status;
    status &= ~static_cast<std::uint32_t>(value & status_clear_bits);
    return;
  }
  if (contains(access.address, receive_format_base, receive_masks.size())) {
    const auto index = (access.address - receive_format_base) / word_bytes;
    state.receive_format[index] = static_cast<std::uint32_t>(value) & receive_masks[index];
    return;
  }
  if (contains(access.address, transmit_format_base, transmit_masks.size())) {
    const auto index = (access.address - transmit_format_base) / word_bytes;
    state.transmit_format[index] = static_cast<std::uint32_t>(value) & transmit_masks[index];
    return;
  }
  if (const auto index = serializer_at(access.address)) {
    state.serializers[*index] = static_cast<std::uint32_t>(value) & serializer_control_mask;
    return;
  }

  if (access.address == pin_function || access.address == pin_direction) {
    auto &pins = access.address == pin_function ? state.pin_function : state.pin_direction;
    pins = static_cast<std::uint32_t>(value) & valid_pins;
    return;
  }
  if (access.address == data_port) {
    if ((state.write_fifo & fifo_enable) == 0) {
      throw std::runtime_error("McASP data write needs an enabled FIFO or a live serializer");
    }
    if (state.transmit_level < state.transmit_words.size()) {
      const auto tail = (state.transmit_head + state.transmit_level) % state.transmit_words.size();
      state.transmit_words[tail] = static_cast<std::uint32_t>(value);
      ++state.transmit_level;
    }
    return;
  }
  if (access.address != write_fifo && access.address != read_fifo) {
    throw std::runtime_error("Unsupported McASP register write");
  }
  configure_fifo(state, access.address == write_fifo, static_cast<std::uint32_t>(value));
}

void Mcasp::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested McASP transaction"); }
  pending_ = current_;
}

void Mcasp::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Mcasp::abort_instruction() noexcept {
  pending_.reset();
}

}
