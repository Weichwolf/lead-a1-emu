// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/uart.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t data = 0x00;
constexpr std::uint32_t interrupt_enable = 0x04;
constexpr std::uint32_t interrupt_fifo = 0x08;
constexpr std::uint32_t line_control = 0x0c;
constexpr std::uint32_t modem_control = 0x10;
constexpr std::uint32_t line_status = 0x14;
constexpr std::uint32_t divisor_low = 0x20;
constexpr std::uint32_t divisor_high = 0x24;
constexpr std::uint32_t power = 0x30;
constexpr std::uint32_t mode = 0x34;
constexpr std::uint32_t latch_access = 0x80;
constexpr std::uint32_t byte_mask = 0xff;
constexpr std::uint32_t modem_mask = 0x3e;
constexpr std::uint32_t power_control_mask = 0x6001;
constexpr std::uint32_t power_reserved_readback = 0x0002;
constexpr std::uint32_t fifo_enable = 1;
constexpr std::uint32_t fifo_config_mask = 0xc9;
constexpr std::uint32_t fifo_enabled_status = 0xc0;
constexpr std::uint32_t no_interrupt = 1;
constexpr std::uint32_t transmitter_empty = 0x60;
constexpr unsigned int word_bytes = 4;

}

std::uint64_t Uart::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid UART register width"); }
  const auto &state = pending_ ? *pending_ : current_;
  const bool latch = (state.line_control & latch_access) != 0;
  switch (access.address) {
    // A fresh, idle receiver exposes the reset RBR value.
    case data: return latch ? state.dll : 0;
    case interrupt_enable: return latch ? state.dlh : 0;
    case interrupt_fifo:
      return no_interrupt | ((state.fifo_control & fifo_enable) != 0 ? fifo_enabled_status : 0);
    case line_control: return state.line_control;
    case modem_control: return state.modem_control;
    case line_status: return transmitter_empty;
    case divisor_low: return state.dll;
    case divisor_high: return state.dlh;
    case power: return power_reserved_readback | state.power;
    case mode: return state.mode;
    default: throw std::runtime_error("Unsupported UART register read");
  }
}

void Uart::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid UART register width"); }
  auto &state = pending_ ? *pending_ : current_;
  const bool latch = (state.line_control & latch_access) != 0;
  const auto byte = static_cast<std::uint32_t>(value & byte_mask);
  switch (access.address) {
    case data:
      if (!latch) { throw std::runtime_error("UART transmit link is unavailable"); }
      state.dll = byte;
      break;
    case interrupt_enable:
      if (latch) {
        state.dlh = byte;
      } else if (byte != 0) {
        throw std::runtime_error("UART interrupt routing is unavailable");
      }
      break;
    case interrupt_fifo:
      // FIFO reset bits are commands. An idle UART has no buffered bytes.
      state.fifo_control = (byte & fifo_enable) != 0 ? byte & fifo_config_mask : 0;
      break;
    case line_control: state.line_control = byte; break;
    case modem_control: state.modem_control = byte & modem_mask; break;
    case divisor_low: state.dll = byte; break;
    case divisor_high: state.dlh = byte; break;
    case power: state.power = static_cast<std::uint32_t>(value & power_control_mask); break;
    case mode: state.mode = byte & 1; break;
    default: throw std::runtime_error("Unsupported UART register write");
  }
}

void Uart::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested UART transaction"); }
  pending_ = current_;
}

void Uart::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Uart::abort_instruction() noexcept {
  pending_.reset();
}

}
