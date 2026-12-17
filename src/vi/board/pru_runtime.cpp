// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/pru_runtime.hpp"

#include "vi/board/contact_scan_port.hpp"
#include "vi/mcu/pru_control.hpp"
#include "vi/mcu/pru_ram.hpp"
#include "vi/mcu/pruss_intc.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <ios>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t peer_base = 0x2000;
constexpr std::uint32_t data_ram_size = 0x200;
constexpr std::uint32_t intc_base = 0x4000;
constexpr std::uint32_t intc_limit = 0x7000;
constexpr unsigned int word_bytes = 4;
constexpr unsigned int bits_per_byte = 8;
constexpr unsigned int host0_input = 30;
constexpr unsigned int host1_input = 31;

std::uint32_t assemble(std::span<const std::uint8_t> bytes) {
  std::uint32_t value{};
  for (unsigned int i = 0; i < bytes.size(); ++i) {
    value |= std::uint32_t{bytes[i]} << (i * bits_per_byte);
  }
  return value;
}

}

bool PruRuntime::needs_clock() const noexcept {
  return devices_.control.reset_pending() || devices_.control.instruction_enabled();
}

std::uint32_t PruRuntime::host_input() const {
  return (std::uint32_t{devices_.interrupts.host_asserted(0)} << host0_input) |
         (std::uint32_t{devices_.interrupts.host_asserted(1)} << host1_input);
}

bool PruRuntime::polling() try {
  return !devices_.control.reset_pending() && devices_.control.instruction_enabled() &&
         core_.polling(*this, host_input());
} catch (const std::exception &) {

  // The scalar event reports an invalid fetch or branch at its actual clock.
  return false;
}

bool PruRuntime::advance_poll(std::uint64_t clocks) {
  if (devices_.control.reset_pending() || !devices_.control.instruction_enabled() ||
      !core_.advance_poll(*this, {.input = host_input(), .clocks = clocks})) {
    return false;
  }
  if (clocks != 0) { devices_.control.retire(core_.state().pc, false); }
  return true;
}

void PruRuntime::tick() {
  if (devices_.control.reset_pending()) {
    core_.reset();
    devices_.control.complete_reset();
    return;
  }
  if (!devices_.control.instruction_enabled()) { return; }
  try {
    if (core_.state().halted) { core_.resume(); }
    core_.step(*this, host_input());
  } catch (const std::exception &error) {
    std::ostringstream message;
    message << "PRU word PC 0x" << std::hex << core_.state().pc << ": " << error.what();
    throw std::runtime_error(message.str());
  }
  devices_.control.retire(core_.state().pc, core_.state().halted);
}

std::uint32_t PruRuntime::fetch(std::uint16_t word_address) {
  const MemoryAccess access{.address = word_address * word_bytes, .size = word_bytes};
  std::array<std::uint8_t, word_bytes> bytes{};
  try {
    devices_.instruction.load(access.address, bytes);
  } catch (const std::exception &error) {
    throw MemoryFault(AccessKind::fetch, access, core_.state().pc, error.what());
  }
  return assemble(bytes);
}

std::uint32_t PruRuntime::constant(unsigned int index) const {
  // AM18x PRUSS migration guide, Table 5.
  switch (index) {
    case 0: return intc_base;
    case 3: return 0;
    case 4: return peer_base;
    default: throw std::runtime_error("Unmapped AM18x PRU constant table entry");
  }
}

std::optional<PruRuntime::RamPort> PruRuntime::local_ram(std::uint32_t address) const {
  if (address < data_ram_size) { return RamPort{.ram = devices_.local, .offset = address}; }
  if (address >= peer_base && address < peer_base + data_ram_size) {
    return RamPort{.ram = devices_.peer, .offset = address - peer_base};
  }
  return {};
}

std::span<std::byte> PruRuntime::system_ram_range(MemoryAccess access) const {
  for (const auto &[base, bytes] : system_ram_) {
    if (access.address < base) { continue; }
    const auto offset = access.address - base;
    if (offset <= bytes.size() && access.size <= bytes.size() - offset) {
      return bytes.subspan(offset, access.size);
    }
  }
  throw std::runtime_error("Unmapped PRU bus range");
}

void PruRuntime::load(std::uint32_t address, std::span<std::uint8_t> bytes) {
  const MemoryAccess access{.address = address, .size = static_cast<unsigned int>(bytes.size())};
  try {
    if (const auto port = local_ram(address)) {
      port->ram.load(port->offset, bytes);
    } else if (address == ContactScanPort::base) {
      const auto value = devices_.contacts.read({.address = 0, .size = access.size});
      bytes[0] = static_cast<std::uint8_t>(value);
      bytes[1] = static_cast<std::uint8_t>(value >> bits_per_byte);
    } else if (address >= intc_base && address < intc_limit && bytes.size() == word_bytes) {
      const auto value =
          devices_.interrupts.read({.address = address - intc_base, .size = word_bytes});
      for (unsigned int i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<std::uint8_t>(value >> (i * bits_per_byte));
      }
    } else {
      std::ranges::transform(
          system_ram_range(access), bytes.begin(), std::to_integer<std::uint8_t>);
    }
  } catch (const std::exception &error) {
    throw MemoryFault(AccessKind::read, access, core_.state().pc, error.what());
  }
}

void PruRuntime::store(std::uint32_t address, std::span<const std::uint8_t> bytes) {
  const MemoryAccess access{.address = address, .size = static_cast<unsigned int>(bytes.size())};
  try {
    if (const auto port = local_ram(address)) {
      port->ram.store(port->offset, bytes);
    } else if (address == ContactScanPort::base && bytes.size() == 1) {
      devices_.contacts.write({.address = 0, .size = access.size}, bytes.front());
    } else if (address >= intc_base && address < intc_limit && bytes.size() == word_bytes) {
      devices_.interrupts.write({.address = address - intc_base, .size = word_bytes},
                                assemble(bytes));
    } else {
      std::ranges::copy(std::as_bytes(bytes), system_ram_range(access).begin());
    }
  } catch (const std::exception &error) {
    throw MemoryFault(AccessKind::write, access, core_.state().pc, error.what());
  }
}

}
