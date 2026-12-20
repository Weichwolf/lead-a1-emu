// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/mcasp.hpp"

#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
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
constexpr std::uint32_t receive_machine = 0x08;
constexpr std::uint32_t transmit_machine = 0x0800;
constexpr std::uint32_t receive_frame = 0x10;
constexpr std::uint32_t transmit_frame = 0x1000;
constexpr std::uint32_t internal_bit_clock = 1U << 5;
constexpr std::uint32_t asynchronous_clocks = 1U << 6;
constexpr unsigned int bit_clock_control_index = 3;
constexpr unsigned int interrupt_control_index = 6;
constexpr std::uint32_t write_fifo = 0x1010;
constexpr std::uint32_t write_fifo_level = 0x1014;
constexpr std::uint32_t read_fifo = 0x1018;
constexpr std::uint32_t read_fifo_level = 0x101c;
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
constexpr std::uint32_t status_overrun_or_underrun = 1;
constexpr std::uint32_t status_frame_start = 1U << 6;
constexpr std::uint32_t status_dma_error = 1U << 7;
constexpr std::uint32_t interrupt_aligned_status = 0x37;
constexpr unsigned int dma_error_enable_shift = 4;
constexpr unsigned int tdm_slots = 12;
constexpr unsigned int tdm_word_bits = 32;
constexpr std::uint32_t tdm_active_mask = 0xff;
constexpr std::uint32_t serializer_base = 0x180;
constexpr std::uint32_t serializer_limit = 0x1c0;
constexpr std::uint32_t serializer_control_mask = 0xf;
constexpr std::uint32_t serializer_mode_mask = 0x3;
constexpr std::uint32_t serializer_transmit = 1;
constexpr std::uint32_t serializer_receive = 2;
constexpr std::uint32_t transmit_buffer_ready = 0x10;
constexpr std::uint32_t receive_buffer_ready = 0x20;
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

std::uint32_t interrupt_causes(std::uint32_t flags) noexcept {
  const auto causes = (flags & interrupt_aligned_status) |
                      ((flags & status_dma_error) >> dma_error_enable_shift) |
                      ((flags & status_frame_start) << 1);
  return causes;
}

bool external_tdm(const std::array<std::uint32_t, 7> &configuration) noexcept {
  constexpr std::uint32_t msb_first_32bit = 0x80f0;
  constexpr std::uint32_t external_12_slots = 0x600;
  return configuration[0] == all_word_bits && configuration[1] == msb_first_32bit &&
         configuration[2] == external_12_slots && configuration[3] == 0 && configuration[4] == 0 &&
         configuration[5] == tdm_active_mask;
}

}

bool Mcasp::transmit_refill_required() const noexcept {
  return (latched_control_ & transmit_serializer) != 0 && !current_.transmit_buffer &&
         current_.transmit_level != 0;
}

std::optional<std::uint32_t> Mcasp::receive_fifo_input() const noexcept {
  return current_.receive_level < current_.receive_words.size() ? current_.receive_buffer
                                                                : std::nullopt;
}

std::optional<bool> Mcasp::serial_output() const noexcept {
  return (latched_control_ & transmit_frame) != 0 ? std::optional{tdm_.output} : std::nullopt;
}

bool Mcasp::serial_fifo_service_pending() const noexcept {
  return transmit_refill_required() || receive_fifo_input().has_value();
}

void Mcasp::service_serial_fifos() {
  if (pending_) { throw std::logic_error("McASP FIFO service during an instruction"); }
  held_output_.reset();
  if (transmit_refill_required()) {
    current_.transmit_buffer = current_.transmit_words[current_.transmit_head];
    current_.transmit_head = (current_.transmit_head + 1) % current_.transmit_words.size();
    --current_.transmit_level;
    current_.transmit_status &= ~status_data_ready;
  }
  if (const auto word = receive_fifo_input()) {
    const auto tail =
        (current_.receive_head + current_.receive_level) % current_.receive_words.size();
    current_.receive_words[tail] = *word;
    current_.receive_buffer.reset();
    ++current_.receive_level;
    current_.receive_status &= ~status_data_ready;
  }
}

void Mcasp::publish_aclkx_level(bool level) noexcept {
  clock_ = level;
  held_output_.reset();
}

void Mcasp::sample_aclkx(std::optional<bool> input) {
  const bool rising = clock_ == false && input == true;
  if (!input) {
    clock_.reset();
    held_output_.reset();
    return;
  }
  service_serial_fifos();
  clock_ = input;
  if (latched_control_ == current_.requested_control) { return; }
  if (current_.sync_edges != 0) {
    if (rising) { --current_.sync_edges; }
    return;
  }
  if (--current_.sync_ticks == 0) { latch_serial_controls(); }
}

void Mcasp::latch_serial_controls() noexcept {
  const auto changed = latched_control_ ^ current_.requested_control;
  if ((changed & receive_serializer) != 0) {
    current_.receive_buffer.reset();
    current_.receive_status &= ~status_data_ready;
  }
  if ((changed & transmit_serializer) != 0) {
    current_.transmit_buffer.reset();
    current_.transmit_status =
        (current_.transmit_status & ~status_data_ready) |
        ((current_.requested_control & transmit_serializer) != 0 ? status_data_ready : 0);
  }
  latched_control_ = current_.requested_control;
}

std::optional<Mcasp::SerialControlWait> Mcasp::serial_control_wait() const noexcept {
  if (latched_control_ == current_.requested_control) { return {}; }
  return SerialControlWait{.rising_edges = current_.sync_edges,
                           .following_samples = current_.sync_ticks};
}

bool Mcasp::tdm_released() const noexcept {
  return (latched_control_ & (receive_frame | transmit_frame)) != 0;
}

void Mcasp::advance_serial_controls(bool clock_level, SerialControlWait elapsed) {
  if (pending_ || serial_fifo_service_pending()) {
    throw std::runtime_error("McASP control clock crossed an earlier FIFO or MMIO boundary");
  }
  if (const auto wait = serial_control_wait()) {
    if (elapsed.rising_edges > wait->rising_edges ||
        elapsed.following_samples > wait->following_samples ||
        (elapsed.following_samples != 0 && elapsed.rising_edges < wait->rising_edges)) {
      throw std::runtime_error("McASP serial control clock crossed a synchronization deadline");
    }
    current_.sync_edges -= elapsed.rising_edges;
    current_.sync_ticks -= elapsed.following_samples;
    if (current_.sync_ticks == 0) { latch_serial_controls(); }
  }
  if ((latched_control_ & (receive_frame | transmit_frame)) == 0) {
    tdm_.active = false;
    tdm_.word_started = false;
    tdm_.output = false;
  }
  clock_ = clock_level;
  held_output_.reset();
}

std::optional<Mcasp::StableSerialOutput>
Mcasp::stable_serial_output(McaspSerialLines lines) const noexcept {
  if (pending_ || lines.clock != clock_ || lines.frame != tdm_.frame ||
      latched_control_ != current_.requested_control ||
      (lines.clock && serial_fifo_service_pending())) {
    return {};
  }
  if ((latched_control_ & (receive_frame | transmit_frame)) == 0) {
    if (tdm_.active || tdm_.word_started || tdm_.output) { return {}; }
  } else if (!lines.clock || !lines.frame) {
    return {};
  }
  return StableSerialOutput{.data = serial_output()};
}

std::optional<bool> Mcasp::observe(McaspSerialLines lines) {
  if (held_output_ && lines.clock == clock_ && lines.frame == tdm_.frame) {
    return held_output_->data;
  }
  const auto previous_clock = clock_;
  sample_aclkx(lines.clock);
  const auto previous_frame = tdm_.frame;
  tdm_.frame = lines.frame;
  if ((latched_control_ & (receive_frame | transmit_frame)) == 0) {
    tdm_.active = false;
    tdm_.word_started = false;
    tdm_.output = false;
    held_output_ = stable_serial_output(lines);
    return {};
  }
  if (!lines.clock || !lines.frame) {
    throw std::runtime_error("Unresolved McASP TDM timing pins");
  }
  if (previous_frame == false && lines.frame == true) { start_serial_frame(); }
  if (tdm_.active && previous_clock == true && lines.clock == false) {
    if (receives_current_slot()) {
      if (!lines.receive) { throw std::runtime_error("Unresolved McASP TDM receive bit"); }
      tdm_.receive_word = (tdm_.receive_word << 1) | static_cast<std::uint32_t>(*lines.receive);
    }
    if (++tdm_.bit == tdm_word_bits) { finish_serial_word(tdm_.receive_word); }
  } else if (tdm_.active && previous_clock == false && lines.clock == true) {
    if (tdm_.bit == 0) { start_serial_word(); }
    tdm_.output = ((tdm_.transmit_word >> (tdm_word_bits - 1 - tdm_.bit)) & 1U) != 0;
  }
  held_output_ = stable_serial_output(lines);
  return serial_output();
}

std::optional<std::uint32_t> Mcasp::begin_tdm_word(bool frame_start) {
  const bool boundary = frame_start ? !tdm_.active : tdm_.active;
  if (pending_ || latched_control_ != current_.requested_control ||
      (latched_control_ & (receive_frame | transmit_frame)) == 0 || tdm_.word_started ||
      tdm_.bit != 0 || !boundary) {
    throw std::runtime_error("McASP TDM word start requires a settled frame boundary");
  }
  if (((latched_control_ & receive_frame) != 0 && !external_tdm(current_.receive_format)) ||
      ((latched_control_ & transmit_frame) != 0 && !external_tdm(current_.transmit_format))) {
    throw std::runtime_error("Unsupported McASP TDM word format");
  }
  held_output_.reset();
  if (frame_start) {
    start_serial_frame();
  } else {
    start_serial_word();
  }
  return tdm_.transmitting ? std::optional{tdm_.transmit_word} : std::nullopt;
}

void Mcasp::complete_tdm_word(std::optional<std::uint32_t> received) {
  if (pending_ || latched_control_ != current_.requested_control || !tdm_.active ||
      !tdm_.word_started || tdm_.bit != 0 ||
      (latched_control_ & (receive_frame | transmit_frame)) == 0) {
    throw std::runtime_error("McASP TDM word completion requires a settled open word");
  }
  if (receives_current_slot() && !received) {
    throw std::runtime_error("Unresolved McASP TDM receive word");
  }
  held_output_.reset();
  finish_serial_word(received.value_or(0));
}

bool Mcasp::receives_current_slot() const noexcept {
  return tdm_.receiving && (tdm_active_mask & (1U << tdm_.slot)) != 0;
}

void Mcasp::start_serial_frame() {
  if (tdm_.active) { throw std::runtime_error("McASP frame sync interrupted an active frame"); }
  tdm_.slot = 0;
  tdm_.bit = 0;
  tdm_.active = true;
  tdm_.receiving = (latched_control_ & receive_frame) != 0;
  tdm_.transmitting = (latched_control_ & transmit_frame) != 0;
  if (tdm_.receiving) { current_.receive_status |= status_frame_start; }
  if (tdm_.transmitting) { current_.transmit_status |= status_frame_start; }
  start_serial_word();
}

void Mcasp::start_serial_word() {
  if (tdm_.bit != 0) { return; }
  const bool selected = (tdm_active_mask & (1U << tdm_.slot)) != 0;
  // A frame edge and the first rising clock may both qualify this word.
  if (tdm_.word_started) { return; }
  tdm_.word_started = true;
  tdm_.receive_word = 0;
  tdm_.transmit_word = 0;
  if (tdm_.transmitting && selected) {
    if (current_.transmit_buffer) {
      tdm_.transmit_word = *current_.transmit_buffer;
      current_.transmit_buffer.reset();
      current_.transmit_status |= status_data_ready;
    } else {
      current_.transmit_status |= status_overrun_or_underrun;
    }
  }
  tdm_.output = (tdm_.transmit_word >> (tdm_word_bits - 1)) != 0;
}

void Mcasp::finish_serial_word(std::uint32_t received) {
  if (receives_current_slot()) {
    if (current_.receive_buffer) {
      current_.receive_status |= status_overrun_or_underrun;
    } else {
      current_.receive_buffer = received;
      current_.receive_status |= status_data_ready;
    }
  }
  tdm_.bit = 0;
  tdm_.word_started = false;
  if (++tdm_.slot == tdm_slots) {
    tdm_.active = false;
    tdm_.output = false;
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
    const auto mode = control & serializer_mode_mask;
    const bool tx_ready = mode == serializer_transmit &&
                          (latched_control_ & transmit_serializer) != 0 && !state.transmit_buffer;
    const bool rx_ready = mode == serializer_receive && state.receive_buffer.has_value();
    return control | (tx_ready ? transmit_buffer_ready : 0) | (rx_ready ? receive_buffer_ready : 0);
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
    case read_fifo_level: return state.receive_level;
    default: throw std::runtime_error("Unsupported McASP register read");
  }
}

void Mcasp::request_reset(State &state, std::uint32_t requested) const {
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
  if (((requested & receive_frame) != 0 && (requested & receive_machine) == 0) ||
      ((requested & transmit_frame) != 0 && (requested & transmit_machine) == 0) ||
      ((requested & (receive_frame | receive_machine)) != 0 &&
       ((requested & receive_serializer) == 0 || !external_tdm(state.receive_format))) ||
      ((requested & (transmit_frame | transmit_machine)) != 0 &&
       ((requested & transmit_serializer) == 0 || !external_tdm(state.transmit_format)))) {
    throw std::runtime_error("Unsupported McASP TDM state machine release");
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
  } else {
    state.receive_head = 0;
    state.receive_level = 0;
  }
  configuration = updated;
}

void Mcasp::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid McASP register width"); }
  held_output_.reset();
  auto &state = pending_ ? *pending_ : current_;
  if (const auto mask = control_mask(access.address); mask != 0) {
    request_reset(state,
                  (state.requested_control & ~mask) | (static_cast<std::uint32_t>(value) & mask));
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

unsigned Mcasp::private_tdm_words() const noexcept {
  // MMIO materializes earlier words on demand. Only an IRQ or a DMA
  // request can otherwise expose the FIFO to ARM within an active frame.
  if (!tdm_.active || pending_ || serial_control_wait() || serial_fifo_service_pending() ||
      interrupt_pending() || dma_requested(true) || dma_requested(false)) {
    return 0;
  }
  const auto capacity = [](std::uint32_t config, std::size_t available) {
    const auto threshold = (config >> fifo_event_shift) & fifo_count_mask;
    if ((config & fifo_enable) == 0 || available >= threshold) { return 0U; }
    return static_cast<unsigned>(threshold - available - 1);
  };
  auto words = tdm_slots - tdm_.slot;
  if (tdm_.transmitting) {
    if (!current_.transmit_buffer ||
        (current_.transmit_format[interrupt_control_index] & status_data_ready) != 0) {
      return 0;
    }
    words = std::min(
        words,
        capacity(current_.write_fifo, current_.transmit_words.size() - current_.transmit_level));
  }
  if (tdm_.receiving) {
    if (current_.receive_buffer ||
        (current_.receive_format[interrupt_control_index] & status_data_ready) != 0) {
      return 0;
    }
    words = std::min(words, capacity(current_.read_fifo, current_.receive_level));
  }
  // The final slots are inactive in the qualified 12-slot format.
  if (!tdm_.transmitting && !tdm_.receiving) { return 0; }
  if ((tdm_active_mask >> tdm_.slot) == 0) { return tdm_slots - tdm_.slot; }
  return words;
}

bool Mcasp::dma_requested(bool transmitting) const noexcept {
  const auto configuration = transmitting ? current_.write_fifo : current_.read_fifo;
  const auto threshold = (configuration >> fifo_event_shift) & fifo_count_mask;
  const auto available = transmitting ? current_.transmit_words.size() - current_.transmit_level
                                      : current_.receive_level;
  return (configuration & fifo_enable) != 0 && available >= threshold;
}

bool Mcasp::interrupt_pending() const noexcept {
  return (interrupt_causes(current_.receive_status) &
          current_.receive_format[interrupt_control_index]) != 0 ||
         (interrupt_causes(current_.transmit_status) &
          current_.transmit_format[interrupt_control_index]) != 0;
}

void Mcasp::dma_write(std::span<const std::uint32_t> words) {
  if (pending_ || (current_.write_fifo & fifo_enable) == 0 ||
      words.size() > current_.transmit_words.size() - current_.transmit_level) {
    throw std::runtime_error("McASP transmit FIFO cannot accept the DMA frame");
  }
  for (const auto word : words) { write({.address = data_port, .size = word_bytes}, word); }
}

void Mcasp::dma_read(std::span<std::uint32_t> words) {
  if (pending_ || (current_.read_fifo & fifo_enable) == 0 ||
      words.size() > current_.receive_level) {
    throw std::runtime_error("McASP receive FIFO cannot supply the DMA frame");
  }
  held_output_.reset();
  for (auto &word : words) {
    word = current_.receive_words[current_.receive_head];
    current_.receive_head = (current_.receive_head + 1) % current_.receive_words.size();
    --current_.receive_level;
  }
}

void Mcasp::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested McASP transaction"); }
  pending_ = current_;
  held_output_.reset();
}

void Mcasp::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Mcasp::abort_instruction() noexcept {
  pending_.reset();
}

}
