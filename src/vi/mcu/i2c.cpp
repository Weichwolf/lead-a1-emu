// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/i2c.hpp"

#include "vi/memory.hpp"

#include <bit>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t interrupt_mask_offset = 0x04;
constexpr std::uint32_t low_divider_offset = 0x0c;
constexpr std::uint32_t high_divider_offset = 0x10;
constexpr std::uint32_t count_offset = 0x14;
constexpr std::uint32_t receive_offset = 0x18;
constexpr std::uint32_t address_offset = 0x1c;
constexpr std::uint32_t transmit_offset = 0x20;
constexpr std::uint32_t mode_offset = 0x24;
constexpr std::uint32_t vector_offset = 0x28;
constexpr std::uint32_t prescaler_offset = 0x30;
constexpr std::uint32_t pin_input_offset = 0x50;
constexpr std::uint32_t scl = 1;
constexpr std::uint32_t sda = 2;
constexpr std::uint32_t reset_release = 0x20;
constexpr std::uint32_t start = 0x2000;
constexpr std::uint32_t stop = 0x0800;
constexpr std::uint32_t repeat = 0x0080;
constexpr std::uint32_t master = 0x0400;
constexpr std::uint32_t transmit = 0x0200;
constexpr std::uint32_t receive_ready = 0x08;
constexpr std::uint32_t register_ready = 0x04;
constexpr std::uint32_t transmit_ready = 0x10;
constexpr std::uint32_t stopped = 0x20;
constexpr std::uint32_t missing_ack = 0x02;
constexpr std::uint32_t transfer_mode_bits =
    reset_release | master | transmit | start | stop | repeat;
constexpr std::uint32_t slave_address_mask = 0x7f;
constexpr std::uint32_t scl_busy = 0x1000;
constexpr std::uint32_t low_interrupt_events = 0x3f;
constexpr std::uint32_t interrupt_mask_bits = 0x7f;
constexpr unsigned int address_matched_event = 6;
constexpr unsigned int address_matched_status_shift = 9;
constexpr std::uint32_t write_one_to_clear = 0x703f;
constexpr std::uint32_t prescaler_mask = 0xff;
constexpr std::uint32_t divider_mask = 0xffff;
constexpr unsigned int register_width = 4;

std::uint32_t enabled_events(std::uint32_t status, std::uint32_t mask) noexcept {
  const auto address_matched = (status >> address_matched_status_shift) & 1U;
  return ((status & low_interrupt_events) | (address_matched << address_matched_event)) & mask;
}

}

std::optional<I2cTransfer> I2c::transfer() const {
  const bool receiving =
      (current_.mode & (master | transmit)) == master && current_.remaining != 0 && !current_.input;
  if (!current_.address_pending && !current_.output && !current_.stop_pending && !receiving) {
    return {};
  }
  constexpr unsigned int bits_with_ack = 9;
  constexpr unsigned int divider_offset = 5;
  const auto correction =
      current_.prescaler < 2 ? 2 - current_.prescaler + divider_offset : divider_offset;
  const auto period = std::uint64_t{current_.prescaler + 1} *
                      (current_.low_divider + current_.high_divider + 2 * correction);
  auto phase = I2cPhase::data;
  if (current_.stop_pending) {
    phase = I2cPhase::stop;
  } else if (current_.address_pending) {
    phase = I2cPhase::address;
  }
  return I2cTransfer{.phase = phase,
                     .address = current_.address,
                     .data = phase == I2cPhase::data ? current_.output : std::nullopt,
                     .writing = (current_.mode & transmit) != 0,
                     .remaining = current_.remaining,
                     .module_cycles = period * (phase == I2cPhase::stop ? 1U : bits_with_ack)};
}

std::uint32_t I2c::pending_interrupts() const noexcept {
  return enabled_events(current_.status, current_.interrupt_mask);
}

void I2c::complete_transfer(I2cResponse response) {
  const auto request = transfer();
  if (pending_ || !request) { throw std::logic_error("No I2C transfer to complete"); }
  const bool read_data = request->phase == I2cPhase::data && !request->writing;
  if (response.data.has_value() != (response.accepted && read_data)) {
    throw std::logic_error("I2C peer response does not match the transfer phase");
  }
  auto &state = current_;
  if (state.stop_pending) {
    finish_stop(state);
    return;
  }
  if (state.address_pending) {
    state.address_pending = false;
    state.mode &= ~start;
    if (response.accepted && state.remaining != 0) { return; }
  } else {
    if (response.data) {
      state.input = response.data;
      state.status |= receive_ready;
    } else {
      state.output.reset();
      state.status |= transmit_ready;
    }
    --state.remaining;
    if (response.accepted && state.remaining != 0) { return; }
  }
  state.output.reset();
  state.remaining = 0;
  if (!response.accepted) { state.status |= missing_ack; }
  if ((state.mode & stop) != 0) {
    state.stop_pending = true;
  } else {
    state.status |= register_ready;
  }
}

void I2c::finish_stop(State &state) noexcept {
  state.stop_pending = false;
  state.mode &= ~(master | stop);
  state.status = (state.status & ~scl_busy) | stopped;
}

std::uint32_t I2c::read_vector(State &state) noexcept {
  const auto active = enabled_events(state.status, state.interrupt_mask);
  if (active == 0) { return 0; }
  const auto event = static_cast<unsigned int>(std::countr_zero(active));
  const auto status_bit = event == address_matched_event ? address_matched_status_shift : event;
  state.status &= ~(std::uint32_t{1} << status_bit);
  return event + 1;
}

std::optional<std::uint32_t> I2c::status(const State &state) const noexcept {
  if (state.mode != 0) { return state.status; }
  if (!lines_.scl) { return {}; }
  return state.status | (*lines_.scl ? 0U : scl_busy);
}

std::optional<std::uint32_t> I2c::stable_status() const noexcept {
  return pending_ ? std::nullopt : status(current_);
}

std::uint64_t I2c::read(MemoryAccess access) {
  if (access.size != register_width) { throw std::runtime_error("Invalid I2C register width"); }
  auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case interrupt_mask_offset:
      if (master_ == I2cMaster::scheduled) { return state.interrupt_mask; }
      break;
    case status_offset:
      if (const auto value = status(state)) { return *value; }
      throw std::runtime_error("Unknown I2C SCL level");
    case low_divider_offset: return state.low_divider;
    case high_divider_offset: return state.high_divider;
    case count_offset:
      if (master_ == I2cMaster::scheduled) { return state.count; }
      break;
    case receive_offset: {
      if (master_ == I2cMaster::unbound) { break; }
      const auto received = state.input.value_or(0);
      state.input.reset();
      state.status &= ~receive_ready;
      return received;
    }
    case address_offset:
      if (master_ == I2cMaster::scheduled) { return state.address; }
      break;
    case mode_offset: return state.mode;
    case vector_offset: return read_vector(state);
    case prescaler_offset: return state.prescaler;
    case pin_input_offset:
      if (!lines_.scl || !lines_.sda) { throw std::runtime_error("Unknown I2C pin input"); }
      return (*lines_.scl ? scl : 0U) | (*lines_.sda ? sda : 0U);
    default: break;
  }
  throw std::runtime_error("Unsupported I2C register read");
}

void I2c::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != register_width || value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Invalid I2C register width or value");
  }
  auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case mode_offset: write_mode(state, static_cast<std::uint32_t>(value)); break;
    case interrupt_mask_offset:
      if (master_ == I2cMaster::unbound) { throw std::runtime_error("I2C master is unbound"); }
      state.interrupt_mask = static_cast<std::uint32_t>(value) & interrupt_mask_bits;
      break;
    case status_offset:
      state.status &= ~static_cast<std::uint32_t>(value & write_one_to_clear);
      break;
    case low_divider_offset:
      state.low_divider = static_cast<std::uint32_t>(value & divider_mask);
      break;
    case high_divider_offset:
      state.high_divider = static_cast<std::uint32_t>(value & divider_mask);
      break;
    case count_offset:
      if (master_ == I2cMaster::unbound || state.remaining != 0) {
        throw std::runtime_error("I2C count register is unavailable");
      }
      state.count = static_cast<std::uint16_t>(value);
      break;
    case address_offset:
      if (master_ == I2cMaster::unbound || state.remaining != 0 || value > slave_address_mask) {
        throw std::runtime_error("Unsupported I2C slave address");
      }
      state.address = static_cast<std::uint8_t>(value);
      break;
    case transmit_offset:
      if (state.remaining == 0 || state.output || (state.mode & transmit) == 0) {
        throw std::runtime_error("I2C transmit register is unavailable");
      }
      state.output = static_cast<std::uint8_t>(value);
      state.status &= ~transmit_ready;
      break;
    case prescaler_offset:
      if (state.mode == 0) { state.prescaler = static_cast<std::uint32_t>(value & prescaler_mask); }
      break;
    default: throw std::runtime_error("Unsupported I2C register write");
  }
}

void I2c::write_mode(State &state, std::uint32_t value) {
  if (value == 0) {
    state.mode = 0;
    state.status = State{}.status;
    state.interrupt_mask = 0;
    state.remaining = 0;
    state.address_pending = false;
    state.stop_pending = false;
    state.output.reset();
    state.input.reset();
    return;
  }
  if (value == reset_release && state.remaining == 0 && !state.stop_pending) {
    state.mode = value;
    return;
  }
  if (master_ == I2cMaster::unbound) { throw std::runtime_error("I2C master is unbound"); }
  constexpr auto master_start = reset_release | master | start;
  const auto repeated = (value & repeat) != 0;
  // A zero-count repeat-mode transmit clocks only the address. The owner issues STOP.
  const bool address_probe =
      repeated && (value & (transmit | stop)) == transmit && state.count == 0;
  if ((value & master_start) == master_start && (value & ~transfer_mode_bits) == 0 &&
      (state.mode & reset_release) != 0 && (address_probe || (!repeated && state.count != 0)) &&
      state.remaining == 0 && !state.address_pending && !state.stop_pending && lines_.scl == true &&
      lines_.sda == true) {
    state.mode = value;
    state.status = (state.status & ~register_ready) | scl_busy | transmit_ready;
    state.remaining = state.count;
    state.address_pending = true;
    return;
  }
  if (value == (state.mode | stop) && state.remaining == 0 && !state.address_pending) {
    if ((state.mode & master) != 0) {
      state.mode |= stop;
      state.stop_pending = true;
    }
    return;
  }
  throw std::runtime_error("Unsupported I2C operating mode or transfer request");
}

void I2c::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested I2C transaction"); }
  pending_ = current_;
}

void I2c::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void I2c::abort_instruction() noexcept {
  pending_.reset();
}

}
