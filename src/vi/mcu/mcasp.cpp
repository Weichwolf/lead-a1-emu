// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/mcasp.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t pin_function = 0x10;
constexpr std::uint32_t pin_direction = 0x14;
constexpr std::uint32_t pin_input = 0x1c;
constexpr std::uint32_t aclkx_pin = 1U << 26;
constexpr std::uint32_t valid_pins = 0xfe00ffff;
constexpr std::uint32_t global_control = 0x44;
constexpr std::uint32_t global_reset_mask = 0x1f1f;
constexpr std::uint32_t write_fifo = 0x1010;
constexpr std::uint32_t read_fifo = 0x1018;
constexpr std::uint32_t fifo_enable = 1U << 16;
constexpr unsigned int word_bytes = 4;

}

std::uint64_t Mcasp::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid McASP register width"); }
  const auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case pin_function: return state.pin_function;
    case pin_direction: return state.pin_direction;
    case pin_input:
      if (!aclkx_ || state.pin_function != aclkx_pin || state.pin_direction != 0) {
        throw std::runtime_error("McASP pin sample requires the supplied ACLKX GPIO input");
      }
      // The startup profile supplies low levels on the unused pins.
      return *aclkx_ ? aclkx_pin : 0;
    case global_control: return 0;
    case write_fifo: return state.write_fifo;
    case read_fifo: return state.read_fifo;
    default: throw std::runtime_error("Unsupported McASP register read");
  }
}

void Mcasp::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid McASP register width"); }
  if (access.address == global_control) {
    if ((value & global_reset_mask) != 0) {
      throw std::runtime_error("McASP reset release requires a supplied serial clock");
    }
    return;
  }
  auto &state = pending_ ? *pending_ : current_;
  if (access.address == pin_function || access.address == pin_direction) {
    auto &pins = access.address == pin_function ? state.pin_function : state.pin_direction;
    pins = static_cast<std::uint32_t>(value) & valid_pins;
    return;
  }
  if (access.address != write_fifo && access.address != read_fifo) {
    throw std::runtime_error("Unsupported McASP register write");
  }
  if ((value & fifo_enable) != 0) {
    throw std::runtime_error("McASP FIFO enable requires the serial data path");
  }
  auto &configuration = access.address == write_fifo ? state.write_fifo : state.read_fifo;
  configuration = static_cast<std::uint16_t>(value);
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
