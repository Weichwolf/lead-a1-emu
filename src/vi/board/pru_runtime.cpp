// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/pru_runtime.hpp"

#include "vi/board/contact_scan_port.hpp"
#include "vi/mcu/pru_control.hpp"
#include "vi/mcu/pru_ram.hpp"
#include "vi/mcu/pruss_intc.hpp"
#include "vi/memory.hpp"

#include <algorithm>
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
constexpr std::size_t register_window_limit = 4096;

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

void PruRuntime::reset() noexcept {
  core_.reset();
  invalidate();
}

void PruRuntime::invalidate() noexcept {
  poll_.reset();
  register_pcs_.clear();
  register_settled_ = 0;
}

std::optional<std::uint16_t> PruRuntime::running_pc(std::uint64_t through) const noexcept {
  if (poll_ && through >= poll_->first && ((through - poll_->first) & 1U) == 0) {
    return poll_->alternate;
  }
  if (poll_ && through >= poll_->first && !register_pcs_.empty()) { return predicted_.state().pc; }
  if (!register_pcs_.empty() && through >= register_first_) {
    return register_pcs_[std::min<std::uint64_t>(through - register_first_,
                                                 register_pcs_.size() - 1)];
  }
  return devices_.control.running_pc();
}

std::optional<std::uint64_t> PruRuntime::next_publication(std::uint64_t first) {
  if (!register_pcs_.empty()) { throw std::logic_error("PRU register window already published"); }
  if (!needs_clock()) { return {}; }
  if (devices_.control.reset_pending() || !devices_.control.running()) { return first; }
  if (park_poll(first)) { return {}; }
  predicted_ = core_;
  register_input_ = host_input();
  register_first_ = first;
  // Continue across local branches until a bus issue or a reproducible wait.
  // Retain a finite journal if a loop cannot be proved to wait.
  while (register_pcs_.size() < register_window_limit) {
    const auto previous = predicted_.state().pc;
    try {
      if (!predicted_.step_registers(*this, register_input_)) { break; }
    } catch (const std::exception &) {
      // The public execution at this address reports faults at issue time.
      break;
    }
    const auto pc = predicted_.state().pc;
    register_pcs_.push_back(pc);
    if (pc <= previous) {
      auto loop = predicted_;
      try {
        if (loop.advance_poll(*this, {.input = register_input_, .clocks = 1})) {
          poll_ = {.first = first + register_pcs_.size(),
                   .input = register_input_,
                   .alternate = loop.state().pc};
          return {};
        }
      } catch (const std::exception &) {
        // The owner will report the fault when it issues the boundary.
        break;
      }
    }
  }
  return first + register_pcs_.size();
}

void PruRuntime::settle_registers(std::uint64_t through) {
  if (register_pcs_.empty() || through < register_first_) { return; }
  const auto count =
      1 + std::min<std::uint64_t>(through - register_first_, register_pcs_.size() - 1);
  if (count == register_pcs_.size()) {
    core_ = predicted_;
    register_pcs_.clear();
    register_settled_ = 0;
  } else {
    while (register_settled_ < count) {
      if (!core_.step_registers(*this, register_input_)) {
        throw std::logic_error("PRU register prefix changed before publication");
      }
      ++register_settled_;
    }
  }
  devices_.control.retire(core_.state().pc, false);
}

void PruRuntime::settle(std::uint64_t through) {
  settle_registers(through);
  settle_poll(through);
}

bool PruRuntime::park_poll(std::uint64_t first) try {
  if (!devices_.control.running() || !devices_.control.instruction_enabled()) { return false; }
  auto probe = core_;
  const auto input = host_input();
  if (!probe.advance_poll(*this, {.input = input, .clocks = 1})) { return false; }
  poll_ = Poll{.first = first, .input = input, .alternate = probe.state().pc};
  return true;
} catch (const std::exception &) {

  // The next instruction reports an invalid fetch or branch at its issue time.
  return false;
}

void PruRuntime::settle_poll(std::uint64_t through) {
  if (!poll_ || through < poll_->first) { return; }
  const auto previous = core_.state().pc;
  const auto clocks = 1 + (through - poll_->first);
  if (!core_.advance_poll(*this, {.input = poll_->input, .clocks = clocks})) {
    throw std::logic_error("PRU changed an admitted idle loop before publication");
  }
  if ((clocks & 1U) != 0) { poll_->alternate = previous; }
  poll_->first = through + 1;
  devices_.control.retire(core_.state().pc, false);
}

std::optional<std::uint64_t> PruRuntime::publish_input(std::uint64_t through) {
  const auto input = host_input();
  if ((register_pcs_.empty() || register_input_ == input) && (!poll_ || poll_->input == input)) {
    return {};
  }
  settle(through);
  std::optional<std::uint64_t> first;
  if (!register_pcs_.empty()) {
    first = register_first_ + register_settled_;
  } else if (poll_) {
    first = poll_->first;
  }
  invalidate();
  return first;
}

bool PruRuntime::execute_publication(std::uint64_t timestamp) {
  if (timestamp != 0) { settle_registers(timestamp - 1); }
  if (devices_.control.reset_pending()) {
    core_.reset();
    devices_.control.complete_reset();
    return true;
  }
  if (!devices_.control.instruction_enabled()) { return true; }
  const bool entering = !devices_.control.running();
  bool effect{};
  try {
    if (core_.state().halted) { core_.resume(); }
    const auto input = host_input();
    effect = !core_.step_registers(*this, input);
    if (effect) { core_.step(*this, input); }
  } catch (const std::exception &error) {
    std::ostringstream message;
    message << "PRU word PC 0x" << std::hex << core_.state().pc << ": " << error.what();
    throw std::runtime_error(message.str());
  }
  devices_.control.retire(core_.state().pc, core_.state().halted);
  return entering || effect;
}

std::uint32_t PruRuntime::fetch(std::uint16_t word_address) {
  const MemoryAccess access{.address = word_address * word_bytes, .size = word_bytes};
  try {
    return devices_.instruction.fetch_word(access.address);
  } catch (const std::exception &error) {
    throw MemoryFault(AccessKind::fetch, access, core_.state().pc, error.what());
  }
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
