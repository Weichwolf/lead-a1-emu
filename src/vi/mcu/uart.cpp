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
constexpr std::uint32_t receiver_data_interrupt = 4;
constexpr std::uint32_t receiver_reset_release = 1U << 13;
constexpr std::uint32_t receiver_interrupt_enable = 1;
constexpr std::uint32_t receiver_data_ready = 1;
constexpr std::uint32_t receiver_overrun = 2;

constexpr std::uint32_t transmitter_empty = 0x60;
constexpr unsigned int word_bytes = 4;

}

bool Uart::receive(std::uint8_t byte) {
  if (pending_) { throw std::logic_error("UART receive during an active transaction"); }
  if ((current_.power & receiver_reset_release) == 0) { return false; }
  if ((current_.fifo_control & fifo_enable) != 0) {
    throw std::runtime_error("UART FIFO receive is unavailable");
  }
  current_.overrun = current_.overrun || current_.data_ready;
  current_.receiver_byte = byte;
  current_.data_ready = true;
  return true;
}

bool Uart::receive_interrupt() const noexcept {
  return current_.receive_interrupt_enabled && current_.data_ready;
}

std::uint64_t Uart::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid UART register width"); }
  auto &state = pending_ ? *pending_ : current_;
  const bool latch = (state.line_control & latch_access) != 0;
  switch (access.address) {
    case data:
      if (latch) { return state.dll; }
      state.data_ready = false;
      return state.receiver_byte;
    case interrupt_enable:
      return latch ? state.dlh : static_cast<std::uint32_t>(state.receive_interrupt_enabled);
    case interrupt_fifo: {
      const auto irq = state.receive_interrupt_enabled && state.data_ready ? receiver_data_interrupt
                                                                           : no_interrupt;
      return irq | ((state.fifo_control & fifo_enable) != 0 ? fifo_enabled_status : 0);
    }
    case line_control: return state.line_control;
    case modem_control: return state.modem_control;
    case line_status: {
      const auto status = transmitter_empty | (state.data_ready ? receiver_data_ready : 0) |
                          (state.overrun ? receiver_overrun : 0);
      state.overrun = false;
      return status;
    }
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
      } else {
        if ((byte & ~receiver_interrupt_enable) != 0) {
          throw std::runtime_error("Unsupported UART interrupt source");
        }
        state.receive_interrupt_enabled = (byte & receiver_interrupt_enable) != 0;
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
    case power:
      state.power = static_cast<std::uint32_t>(value & power_control_mask);
      if ((state.power & receiver_reset_release) == 0) {
        state.data_ready = false;
        state.overrun = false;
        state.receiver_byte = 0;
      }
      break;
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
