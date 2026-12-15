// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/uart.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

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
constexpr std::uint32_t transmitter_reset_release = 1U << 14;
constexpr std::uint32_t receiver_interrupt_enable = 1;
constexpr std::uint32_t receiver_data_ready = 1;
constexpr std::uint32_t receiver_overrun = 2;

constexpr std::uint32_t transmitter_holding_empty = 0x20;
constexpr std::uint32_t transmitter_empty = 0x40;
constexpr std::uint32_t loopback_enable = 0x10;
constexpr std::uint32_t format_8n1 = 3;
constexpr std::uint64_t frame_bits = 10;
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

void Uart::bind_receive_read(void *owner, ReceiveReadSink sink) noexcept {
  receive_read_owner_ = owner;
  receive_read_sink_ = sink;
  pending_read_.reset();
}

bool Uart::receive_interrupt() const noexcept {
  return current_.receive_interrupt_enabled && current_.data_ready;
}

bool Uart::transmit_active() const noexcept {
  return current_.transmit_hold.has_value() || current_.transmit_shift.has_value();
}

std::optional<std::uint64_t> Uart::schedule_transmit(std::uint64_t cycles) {
  if (pending_) { throw std::logic_error("UART transmit during an active transaction"); }
  if (current_.transmit_shift) { return current_.transmit_shift->completed_at; }
  if (!current_.transmit_hold) { return {}; }
  const auto held = *current_.transmit_hold;
  if (held.duration > std::numeric_limits<std::uint64_t>::max() - cycles) {
    throw std::overflow_error("UART transmit stop bit exceeds the board clock");
  }
  current_.transmit_shift =
      TransmittedByte{.completed_at = cycles + held.duration, .value = held.value};
  current_.transmit_hold.reset();
  return current_.transmit_shift->completed_at;
}

Uart::TransmittedByte Uart::complete_transmit(std::uint64_t cycles) {
  if (pending_ || !current_.transmit_shift || current_.transmit_shift->completed_at != cycles) {
    throw std::logic_error("UART transmit does not match its wire deadline");
  }
  const auto byte = *current_.transmit_shift;
  current_.transmit_shift.reset();
  return byte;
}

std::uint8_t Uart::read_receive(State &state) noexcept {
  const auto byte = state.receiver_byte;
  if (std::exchange(state.data_ready, false) && receive_read_sink_ != nullptr) {
    if (pending_) {
      pending_read_ = byte;
    } else {
      receive_read_sink_(receive_read_owner_, byte);
    }
  }
  return byte;
}

std::uint64_t Uart::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid UART register width"); }
  auto &state = pending_ ? *pending_ : current_;
  const bool latch = (state.line_control & latch_access) != 0;
  switch (access.address) {
    case data:
      if (latch) { return state.dll; }
      return read_receive(state);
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
      auto status = state.data_ready ? receiver_data_ready : 0;
      if (state.overrun) { status |= receiver_overrun; }
      if (!state.transmit_hold) {
        status |= transmitter_holding_empty;
        if (!state.transmit_shift) { status |= transmitter_empty; }
      }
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

void Uart::write_transmit(State &state, std::uint8_t byte) const {
  const auto divisor = (state.dlh << 8) | state.dll;
  if ((state.power & transmitter_reset_release) == 0 || divisor == 0 ||
      state.line_control != format_8n1 || (state.fifo_control & fifo_enable) != 0 ||
      (state.modem_control & loopback_enable) != 0) {
    throw std::runtime_error("Unsupported UART transmitter configuration");
  }
  if (state.transmit_hold) { throw std::runtime_error("UART transmit holding register is full"); }
  const auto oversampling = state.mode == 0 ? 16U : 13U;
  state.transmit_hold = HoldingRegister{
      .duration = frame_bits * oversampling * divisor * input_clock_period_, .value = byte};
}

void Uart::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Invalid UART register width"); }
  auto &state = pending_ ? *pending_ : current_;
  const bool latch = (state.line_control & latch_access) != 0;
  const auto byte = static_cast<std::uint32_t>(value & byte_mask);
  switch (access.address) {
    case data:
      if (latch) {
        state.dll = byte;
      } else {
        write_transmit(state, static_cast<std::uint8_t>(byte));
      }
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
      if ((byte & fifo_enable) != 0 && (state.transmit_hold || state.transmit_shift)) {
        throw std::runtime_error("Unsupported UART FIFO switch during transmission");
      }
      // FIFO reset bits are commands. An idle UART has no buffered bytes.
      state.fifo_control = (byte & fifo_enable) != 0 ? byte & fifo_config_mask : 0;
      break;
    case line_control: state.line_control = byte; break;
    case modem_control: state.modem_control = byte & modem_mask; break;
    case divisor_low: state.dll = byte; break;
    case divisor_high: state.dlh = byte; break;
    case power:
      state.power = static_cast<std::uint32_t>(value & power_control_mask);
      if ((state.power & transmitter_reset_release) == 0) {
        state.transmit_hold.reset();
        state.transmit_shift.reset();
      }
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
  const auto consumed = std::exchange(pending_read_, std::nullopt);
  if (consumed && receive_read_sink_ != nullptr) {
    receive_read_sink_(receive_read_owner_, *consumed);
  }
}

void Uart::abort_instruction() noexcept {
  pending_.reset();
  pending_read_.reset();
}

}
