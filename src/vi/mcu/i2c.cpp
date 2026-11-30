// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/i2c.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t status_offset = 0x08;
constexpr std::uint32_t low_divider_offset = 0x0c;
constexpr std::uint32_t high_divider_offset = 0x10;
constexpr std::uint32_t mode_offset = 0x24;
constexpr std::uint32_t vector_offset = 0x28;
constexpr std::uint32_t prescaler_offset = 0x30;
constexpr std::uint32_t pin_input_offset = 0x50;
constexpr std::uint32_t scl = 1;
constexpr std::uint32_t sda = 2;
constexpr std::uint32_t reset_release = 0x20;
constexpr std::uint32_t scl_busy = 0x1000;
constexpr std::uint32_t write_one_to_clear = 0x703f;
constexpr std::uint32_t prescaler_mask = 0xff;
constexpr std::uint32_t divider_mask = 0xffff;
constexpr unsigned int register_width = 4;

}

std::uint64_t I2c::read(MemoryAccess access) {
  if (access.size != register_width) { throw std::runtime_error("Invalid I2C register width"); }
  const auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case status_offset:
      if (state.mode != 0) { return state.status; }
      if (!lines_.scl) { throw std::runtime_error("Unknown I2C SCL level"); }
      return state.status | (*lines_.scl ? 0U : scl_busy);
    case low_divider_offset: return state.low_divider;
    case high_divider_offset: return state.high_divider;
    case mode_offset: return state.mode;
    case vector_offset:
      // No interrupt source is enabled in the controller's reset mask.
      return 0;
    case prescaler_offset: return state.prescaler;
    case pin_input_offset:
      if (!lines_.scl || !lines_.sda) { throw std::runtime_error("Unknown I2C pin input"); }
      return (*lines_.scl ? scl : 0U) | (*lines_.sda ? sda : 0U);
    default: throw std::runtime_error("Unsupported I2C register read");
  }
}

void I2c::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != register_width) { throw std::runtime_error("Invalid I2C register width"); }
  auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case mode_offset:
      if (value != 0 && value != reset_release) {
        throw std::runtime_error("Unsupported I2C operating mode or transfer request");
      }
      state.mode = static_cast<std::uint32_t>(value);
      if (state.mode == 0) { state.status = State{}.status; }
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
    case prescaler_offset:
      if (state.mode == 0) { state.prescaler = static_cast<std::uint32_t>(value & prescaler_mask); }
      break;
    default: throw std::runtime_error("Unsupported I2C register write");
  }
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
