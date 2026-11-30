// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/usb.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t revision = 0;
constexpr std::uint32_t usb_revision = 0x4ea10800;
constexpr std::uint32_t control = 4;
constexpr std::uint32_t reset = 1;
constexpr std::uint32_t control_fields = 0x1a;
constexpr std::uint32_t irq_source = 0x20;
constexpr std::uint32_t irq_masked = 0x38;
constexpr std::uint32_t irq_clear = 0x28;
constexpr std::uint32_t irq_mask = 0x2c;
constexpr std::uint32_t irq_mask_set = 0x30;
constexpr std::uint32_t irq_mask_clear = 0x34;
constexpr std::uint32_t irq_fields = 0x01ff1e1f;
constexpr std::uint32_t tx_irq_fields = 0x1f;
constexpr std::uint32_t rx_irq_fields = 0x1e;
constexpr std::uint32_t byte_mask = 0xff;
constexpr std::uint32_t halfword_mask = 0xffff;
constexpr std::uint32_t power_offset = 0x401;
constexpr std::uint32_t power_peripheral_fields = 0xe1;
constexpr std::uint32_t power_resume = 4;
constexpr std::uint32_t tx_irq_enable = 0x406;
constexpr std::uint32_t rx_irq_enable = 0x408;
constexpr std::uint32_t bus_irq_enable = 0x40b;
constexpr std::uint32_t index_offset = 0x40e;
constexpr std::uint32_t index_fields = 0x0f;
constexpr std::uint32_t tx_max_packet = 0x410;
constexpr std::uint32_t rx_max_packet = 0x414;
constexpr std::uint32_t max_packet_fields = 0x7ff;
constexpr std::uint32_t tx_fifo_size = 0x462;
constexpr std::uint32_t rx_fifo_size = 0x463;
constexpr std::uint32_t fifo_size_fields = 0x1f;
constexpr std::uint32_t tx_fifo_address = 0x464;
constexpr std::uint32_t rx_fifo_address = 0x466;
constexpr std::uint32_t fifo_address_fields = 0x1fff;
constexpr std::uint32_t first_endpoint_csr = 0x510;
constexpr std::uint32_t last_endpoint_csr = 0x547;
constexpr std::uint32_t endpoint_stride = 0x10;
constexpr std::uint32_t tx_csr = 2;
constexpr std::uint32_t rx_csr = 6;
constexpr unsigned int word_bytes = 4;
constexpr unsigned int halfword_bytes = 2;

bool flat_endpoint_csr(MemoryAccess access) {
  const auto field = access.address % endpoint_stride;
  return access.size == halfword_bytes && access.address >= first_endpoint_csr &&
         access.address <= last_endpoint_csr && (field == tx_csr || field == rx_csr);
}

}

void Usb::complete_reset() {
  if (pending_ || !current_.resetting) {
    throw std::logic_error("USB0 reset completion without a committed request");
  }
  current_ = {.control = current_.control};
}

std::uint32_t Usb::read_endpoint(const Endpoint &endpoint, MemoryAccess access) {
  if (access.size == 1) {
    if (access.address == tx_fifo_size) { return endpoint.tx.size; }
    if (access.address == rx_fifo_size) { return endpoint.rx.size; }
  }
  if (access.size == halfword_bytes) {
    switch (access.address) {
      case tx_max_packet: return endpoint.tx.maximum_packet;
      case rx_max_packet: return endpoint.rx.maximum_packet;
      case tx_fifo_address: return endpoint.tx.address;
      case rx_fifo_address: return endpoint.rx.address;
      default: break;
    }
  }
  throw std::runtime_error("Unsupported USB0 register read");
}

std::uint64_t Usb::read(MemoryAccess access) {
  const auto &state = pending_ ? *pending_ : current_;
  if (access.size == word_bytes) {
    switch (access.address) {
      case revision: return usb_revision;
      case control: return state.control | (state.resetting ? reset : 0);
      case irq_mask: return state.interrupt_mask;
      case irq_source: return state.pending_interrupts;
      case irq_masked: return state.pending_interrupts & state.interrupt_mask;
      default: break;
    }
  }
  if (state.resetting) { throw std::runtime_error("USB0 core read while resetting"); }
  if (access.size == 1 && access.address == power_offset) { return state.power; }
  if (access.size == 1 && access.address == index_offset) { return state.index; }
  if (access.size == 1 && access.address == bus_irq_enable) { return state.bus_interrupt_enable; }
  if (access.size == halfword_bytes && access.address == tx_irq_enable) {
    return state.tx_interrupt_enable;
  }
  if (access.size == halfword_bytes && access.address == rx_irq_enable) {
    return state.rx_interrupt_enable;
  }
  if (flat_endpoint_csr(access)) { return 0; } // Detached, empty endpoint.
  return read_endpoint(state.endpoints.at(state.index), access);
}

void Usb::write_endpoint(Endpoint &endpoint, MemoryAccess access, std::uint32_t value) {
  if (access.size == 1) {
    switch (access.address) {
      case tx_fifo_size: endpoint.tx.size = value & fifo_size_fields; return;
      case rx_fifo_size: endpoint.rx.size = value & fifo_size_fields; return;
      default: break;
    }
  }
  if (access.size == halfword_bytes) {
    switch (access.address) {
      case tx_max_packet: endpoint.tx.maximum_packet = value & max_packet_fields; return;
      case rx_max_packet: endpoint.rx.maximum_packet = value & max_packet_fields; return;
      case tx_fifo_address: endpoint.tx.address = value & fifo_address_fields; return;
      case rx_fifo_address: endpoint.rx.address = value & fifo_address_fields; return;
      default: break;
    }
  }
  throw std::runtime_error("Unsupported USB0 register write");
}

void Usb::write(MemoryAccess access, std::uint64_t value) {
  auto &state = pending_ ? *pending_ : current_;
  const auto word = static_cast<std::uint32_t>(value);
  if (access.size == word_bytes) {
    switch (access.address) {
      case control:
        state.control = word & control_fields;
        state.resetting = state.resetting || (word & reset) != 0;
        return;
      case irq_clear: state.pending_interrupts &= ~(word & irq_fields); return;
      case irq_mask_set: state.interrupt_mask |= word & irq_fields; return;
      case irq_mask_clear: state.interrupt_mask &= ~(word & irq_fields); return;
      default: break;
    }
  }
  if (state.resetting) { throw std::runtime_error("USB0 core write while resetting"); }
  if (access.size == 1) {
    switch (access.address) {
      case power_offset:
        if ((word & power_resume) != 0) {
          throw std::runtime_error("USB0 resume signaling is unavailable");
        }
        state.power = word & power_peripheral_fields;
        return;
      case bus_irq_enable: state.bus_interrupt_enable = word & byte_mask; return;
      case index_offset:
        if ((word & index_fields) >= endpoint_count) {
          throw std::runtime_error("USB0 endpoint index out of range");
        }
        state.index = word & index_fields;
        return;
      default: break;
    }
  }
  if (access.size == halfword_bytes && access.address == tx_irq_enable) {
    state.tx_interrupt_enable = word & tx_irq_fields;
    return;
  }
  if (access.size == halfword_bytes && access.address == rx_irq_enable) {
    state.rx_interrupt_enable = word & rx_irq_fields;
    return;
  }
  if (flat_endpoint_csr(access)) {
    if ((word & halfword_mask) != 0) {
      throw std::runtime_error("USB0 endpoint transfer is unavailable");
    }
    return;
  }
  write_endpoint(state.endpoints.at(state.index), access, word);
}

void Usb::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested USB0 transaction"); }
  pending_ = current_;
}

void Usb::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Usb::abort_instruction() noexcept {
  pending_.reset();
}

}
