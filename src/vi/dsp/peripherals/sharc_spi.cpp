// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/peripherals/sharc_spi.hpp"

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <ios>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t normal_base = 0x80000;
constexpr std::uint32_t index_mask = normal_base - 1;
constexpr std::uint32_t boot_end = 0x92180;
constexpr std::uint32_t enabled = 1;
constexpr std::uint32_t receive_dma = 2;
constexpr std::uint32_t interrupt_enable = 4;
constexpr std::uint32_t error_interrupt = 0x100;
constexpr std::uint32_t supported_control =
    enabled | receive_dma | interrupt_enable | error_interrupt;
constexpr unsigned int count_modulus = 65536;
constexpr unsigned int word_bits = 32;

void validate(MemoryAccess access) {
  constexpr std::uint32_t control_offset = 16;
  if (access.size != 4 || access.address > control_offset || access.address % 4 != 0) {
    throw std::runtime_error("SHARC SPI DMA requires aligned offset0..16/read-write32");
  }
}

void pump_receive(SharcSpiState &state) {
  constexpr std::uint32_t dma_mode = 2;
  constexpr std::uint32_t mode_mask = 3;
  if ((state.port_control & mode_mask) != dma_mode || (state.control & enabled) == 0 ||
      !state.receive || state.occupied == state.fifo.size()) {
    return;
  }
  state.fifo[state.occupied] = *state.receive;
  ++state.occupied;
  state.receive.reset();
}

void receive_word(SharcSpiState &state) {
  pump_receive(state);
  if (state.receive) {
    state.overflow = true; // GM selects retention or replacement below.
    if ((state.control & (error_interrupt | receive_dma)) == (error_interrupt | receive_dma)) {
      state.interrupt_pending = true;
    }
  }
  constexpr std::uint32_t get_more = 8;
  if (!state.receive || (state.port_control & get_more) != 0) {
    state.receive = state.serial.shift;
    state.receive_latch = state.serial.shift;
    pump_receive(state);
  }
  state.serial.shift = 0;
  state.serial.bits = 0;
}

void begin_transmit_word(SharcSpiState &state) {
  if (state.transmit) {
    state.transmit_shift = state.transmit;
    state.transmit_latch = state.transmit;
    state.transmit.reset();
  } else {
    constexpr std::uint32_t send_zero = 4;
    state.transmit_shift = (state.port_control & send_zero) != 0 ? std::optional<std::uint32_t>{0}
                                                                 : state.transmit_latch;
    state.transmit_underflow = true;
    if ((state.control & (error_interrupt | receive_dma)) == error_interrupt) {
      state.interrupt_pending = true;
    }
  }
}

void transmit_bit(SharcSpiState &state) {
  if (state.serial.bits == 0) { begin_transmit_word(state); }
  state.transmit_bit = state.serial.bits;
}

void parameter_write(SharcSpiState &state, MemoryAccess access, std::uint32_t value) {
  if (state.burst_remaining != 0 ||
      (state.serial.remaining != 0 && (state.control & enabled) != 0)) {
    throw std::runtime_error("SHARC active SPI DMA parameter change not qualified");
  }
  if (access.address == 0) {
    state.serial.next_word = normal_base | (value & index_mask);
  } else if (access.address == 4) {
    state.modifier = static_cast<std::uint16_t>(value);
  } else if (access.address == 8) {
    state.serial.remaining = value & (count_modulus - 1);
    if (state.serial.remaining == 0) { state.serial.remaining = count_modulus; }
  } else {
    throw std::runtime_error("SHARC SPI DMA chaining register not implemented");
  }
}

std::uint32_t status(const SharcSpiState &state) {
  constexpr std::uint32_t busy = 0x8000;
  constexpr std::uint32_t fifo_partial = 0x2000;
  constexpr std::uint32_t fifo_full = 0x3000;
  constexpr std::uint32_t overflow_error = 0x4200;
  constexpr std::uint32_t underflow_error = 0x4400;
  auto result = state.control;
  if ((state.control & enabled) != 0 && state.serial.remaining != 0) { result |= busy; }
  if (state.occupied != 0) {
    result |= state.occupied == state.fifo.size() ? fifo_full : fifo_partial;
  }
  if ((state.control & receive_dma) != 0) {
    if (state.overflow) { result |= overflow_error; }
  } else if (state.transmit_underflow) {
    result |= underflow_error;
  }
  return result;
}

void write_group(SharcMemory &memory, SharcSpiState &state, unsigned int count) {
  const auto modifier = static_cast<std::uint32_t>(state.modifier);
  constexpr std::uint32_t sign = 0x8000;
  constexpr std::uint32_t extension = 0xffff0000;
  const auto step = (modifier & sign) != 0 ? modifier | extension : modifier;
  for (unsigned int index = 0; index < count; ++index) {
    memory.write({.address = state.serial.next_word}, state.fifo[index]);
    const auto sum = std::uint64_t{state.serial.next_word} + step;
    state.serial.next_word = normal_base | static_cast<std::uint32_t>(sum & index_mask);
    --state.serial.remaining;
  }
  for (unsigned int index = count; index < state.occupied; ++index) {
    state.fifo[index - count] = state.fifo[index];
  }
  state.occupied -= count;
  if (state.serial.remaining == 0 && (state.control & interrupt_enable) != 0) {
    state.interrupt_pending = true;
  }
  pump_receive(state);
}

}

SharcSpi::SharcSpi(SharcSpiSlaveBootReference /*reference*/) {
  current_.serial = SharcSpiBoot::slave_reference_214xx().state();
}

SharcSpi::SharcSpi(const SharcBootState &completed_boot) {
  if (completed_boot.remaining != 0 || completed_boot.bits != 0 || completed_boot.shift != 0 ||
      completed_boot.next_word != boot_end || !completed_boot.clock) {
    throw std::runtime_error("SHARC programmable SPI requires completed initial boot reference");
  }
  current_.serial = completed_boot;
}

const SharcSpiState &SharcSpi::state() const {
  return staged_ ? *staged_ : current_;
}

SharcSpiState &SharcSpi::working() {
  return staged_ ? *staged_ : current_;
}

void SharcSpi::check_external_event(const SharcMemory &memory) const {
  if (staged_ || memory.active()) {
    throw std::logic_error("SHARC SPI external event during active instruction transaction");
  }
}

SharcSpiState SharcSpi::observed(const SharcMemory &memory, SharcBootLines lines) const try {
  check_external_event(memory);
  auto next = current_;
  if (!lines.selected) {
    if (next.serial.bits != 0) {
      throw std::runtime_error("SHARC SPI select release within runtime word not qualified");
    }
    next.serial.selected = false;
    next.serial.clock = lines.clock;
  } else if (!next.serial.selected) {
    if (!lines.clock) { throw std::runtime_error("SHARC SPI select requires idle-high clock"); }
    next.serial.selected = true;
    next.serial.clock = lines.clock;
  } else if (next.serial.clock != lines.clock) {
    next.serial.clock = lines.clock;
    if (lines.clock) {
      if (!lines.mosi) { throw std::runtime_error("Unknown SHARC runtime SPI MOSI sample"); }
      if (*lines.mosi) { next.serial.shift |= std::uint32_t{1} << next.serial.bits; }
      ++next.serial.bits;
      if (next.serial.bits == word_bits) { receive_word(next); }
    } else {
      transmit_bit(next);
    }
  }
  return next;
} catch (const std::exception &error) {

  std::ostringstream message;
  message << "SHARC runtime SPI RX edge core-pc=0x" << std::hex << memory.pc() << " word-address=0x"
          << current_.serial.next_word << std::dec << " bit=" << current_.serial.bits << ": "
          << error.what();
  throw std::runtime_error(message.str());
}

void SharcSpi::select_character_endpoint(const SharcMemory &memory, bool selected) {
  check_external_event(memory);
  if (selected != current_.serial.selected && current_.serial.bits != 0) {
    throw std::runtime_error("SHARC SPI select changed within a DMA word");
  }
  current_.serial.selected = selected;
  current_.serial.clock = true;
}

void SharcSpi::begin_halfword(const SharcMemory &memory) {
  check_external_event(memory);
  constexpr unsigned int halfword_bits = 16;
  const auto offset = current_.serial.bits;
  if (!current_.serial.selected || (offset != 0 && offset != halfword_bits)) {
    throw std::runtime_error("Unqualified SHARC SPI halfword delivery");
  }
  if (offset == 0) { begin_transmit_word(current_); }
}

std::uint16_t SharcSpi::exchange_halfword(const SharcMemory &memory, std::uint16_t value) {
  check_external_event(memory);
  constexpr unsigned int halfword_bits = 16;
  auto next = current_;
  const auto offset = next.serial.bits;
  const auto result = static_cast<std::uint16_t>(next.transmit_shift.value_or(~0U) >> offset);
  next.serial.shift |= std::uint32_t{value} << offset;
  next.serial.bits += halfword_bits;
  if (next.serial.bits == word_bits) { receive_word(next); }
  current_ = next;
  return result;
}

bool SharcSpi::unchanged_observation(const SharcMemory &memory,
                                     SharcBootLines lines) const noexcept {
  const auto &serial = current_.serial;
  return !staged_ && !memory.active() && lines.selected == serial.selected &&
         lines.clock == serial.clock && (lines.selected || serial.bits == 0);
}

void SharcSpi::check_observe(const SharcMemory &memory, SharcBootLines lines) const {
  if (!unchanged_observation(memory, lines)) { static_cast<void>(observed(memory, lines)); }
}

void SharcSpi::observe(SharcMemory &memory, SharcBootLines lines) {
  if (!unchanged_observation(memory, lines)) { current_ = observed(memory, lines); }
}

unsigned int SharcSpi::dma_request() const {
  const auto &next = state();
  constexpr std::uint32_t mode_mask = 3;
  constexpr std::uint32_t dma_mode = 2;
  if ((next.port_control & mode_mask) != dma_mode || (next.control & enabled) == 0 ||
      next.serial.remaining == 0 || next.burst_remaining != 0) {
    return 0;
  }
  constexpr unsigned int group = 4;
  const auto count = std::min(group, next.serial.remaining);
  return next.occupied >= count ? count : 0;
}

unsigned int SharcSpi::service_dma(SharcMemory &memory) try {
  check_external_event(memory);
  if (current_.burst_remaining != 0) {
    throw std::runtime_error("SHARC active arbitrated SPI group requires word grants");
  }
  const auto count = dma_request();
  if (count == 0) { return 0; }
  auto next = current_;
  memory.begin_instruction();
  try {
    write_group(memory, next, count);
    memory.commit_instruction();
  } catch (...) {
    memory.abort_instruction();
    throw;
  }
  current_ = next;
  return count;
} catch (const std::exception &error) {

  std::ostringstream message;
  message << "SHARC SPI RX DMA grant core-pc=0x" << std::hex << memory.pc() << " word-address=0x"
          << current_.serial.next_word << std::dec << " remaining=" << current_.serial.remaining
          << " fifo=" << current_.occupied << ": " << error.what();
  throw std::runtime_error(message.str());
}

void SharcSpi::acknowledge_interrupt() {
  if (staged_) { throw std::logic_error("SHARC SPI interrupt acknowledgement during transaction"); }
  current_.interrupt_pending = false;
}

std::uint64_t SharcSpi::read(MemoryAccess access) {
  validate(access);
  const auto &next = state();
  switch (access.address) {
    case 0:
      throw std::runtime_error("SHARC IISPI raw index readback/forced offset bit not qualified");
    case 4: return next.modifier;
    case 8: return next.serial.remaining & (count_modulus - 1);
    case 16: return status(next);
    default: throw std::runtime_error("SHARC SPI DMA chaining register not implemented");
  }
}

void SharcSpi::write(MemoryAccess access, std::uint64_t value) {
  validate(access);
  if (value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("SHARC SPI DMA write exceeds 32 bits");
  }
  auto next = working();
  if (access.address != 16) {
    parameter_write(next, access, static_cast<std::uint32_t>(value));
  } else {
    if ((value & ~std::uint64_t{supported_control}) != 0 ||
        ((value & enabled) != 0 && (value & receive_dma) == 0)) {
      throw std::runtime_error("SHARC SPI DMA transmit/chaining/flush/control not implemented");
    }
    constexpr std::uint32_t mode_mask = 3;
    constexpr std::uint32_t dma_mode = 2;
    if ((value & enabled) != 0 && (next.port_control & mode_mask) != dma_mode) {
      throw std::runtime_error("SHARC DMA enable outside SPI DMA mode not qualified");
    }
    next.control = static_cast<std::uint32_t>(value);
    const bool error = (next.control & receive_dma) != 0 ? next.overflow : next.transmit_underflow;
    if (error && (next.control & error_interrupt) != 0) { next.interrupt_pending = true; }
    pump_receive(next);
  }
  working() = next;
}

void SharcSpi::begin_instruction() {
  if (staged_) { throw std::logic_error("Nested SHARC SPI transaction"); }
  staged_ = current_;
}

void SharcSpi::commit_instruction() noexcept {
  if (staged_) { current_ = *staged_; }
  staged_.reset();
}

void SharcSpi::abort_instruction() noexcept {
  staged_.reset();
}

}
