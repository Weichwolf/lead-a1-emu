// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pru_ram.hpp"

#include "vi/mcu/pru_control.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int word_bytes = 4;
constexpr unsigned int byte_bits = 8;
constexpr unsigned int transfer_bytes = sizeof(std::uint64_t);

}

PruRam::PruRam(const Psc &psc, std::size_t size, const PruControl *instruction_owner)
    : psc_(psc), instruction_owner_(instruction_owner), size_(size) {
  memory_.map({.address = 0, .size = size, .name = "PRU RAM", .executable = false});
}

void PruRam::require_enabled() const {
  if (psc_.pru_state() != ModuleState::enabled) {
    throw std::runtime_error("PRU RAM access while PSC0 holds the module unavailable");
  }
}

void PruRam::check_range(std::uint32_t address, std::size_t size) const {
  if (address > size_ || size > size_ - address) {
    throw std::runtime_error("PRU burst crosses its RAM window");
  }
}

void PruRam::check_access(MemoryAccess access) const {
  require_enabled();
  if (instruction_owner_ != nullptr && instruction_owner_->running()) {
    throw std::runtime_error("ARM instruction RAM access while PRU is running");
  }
  if (instruction_owner_ == nullptr && access.size == 1) { return; }
  if (access.size != word_bytes || access.address % word_bytes != 0) {
    throw std::runtime_error("PRU RAM requires an aligned word access");
  }
}

std::uint64_t PruRam::read(MemoryAccess access) {
  check_access(access);
  return memory_.read(access);
}

void PruRam::write(MemoryAccess access, std::uint64_t value) {
  check_access(access);
  memory_.write(access, value);
}

void PruRam::begin_instruction() {
  memory_.begin_instruction();
}

void PruRam::commit_instruction() noexcept {
  memory_.commit_instruction();
}

void PruRam::abort_instruction() noexcept {
  memory_.abort_instruction();
}

std::uint32_t PruRam::fetch_word(std::uint32_t address) const {
  require_enabled();
  check_range(address, word_bytes);
  return static_cast<std::uint32_t>(memory_.read({.address = address, .size = word_bytes}));
}

void PruRam::load(std::uint32_t address, std::span<std::uint8_t> bytes) {
  require_enabled();
  check_range(address, bytes.size());
  while (!bytes.empty()) {
    const auto count =
        static_cast<unsigned int>(std::min<std::size_t>(transfer_bytes, bytes.size()));
    const auto data = memory_.read_ram({.address = address, .size = count});
    for (unsigned int index = 0; index < count; ++index) {
      // Keep the scalar fault address and the bytes delivered before it.
      if ((data.known & (std::uint32_t{1} << index)) == 0) {
        bytes[index] = static_cast<std::uint8_t>(memory_.read({.address = address + index}));
      } else {
        bytes[index] = static_cast<std::uint8_t>(data.value >> (index * byte_bits));
      }
    }
    bytes = bytes.subspan(count);
    address += count;
  }
}

void PruRam::store(std::uint32_t address, std::span<const std::uint8_t> bytes) {
  require_enabled();
  check_range(address, bytes.size());
  memory_.begin_instruction();
  try {
    while (!bytes.empty()) {
      const auto count =
          static_cast<unsigned int>(std::min<std::size_t>(transfer_bytes, bytes.size()));
      std::uint64_t value{};
      for (unsigned int index = 0; index < count; ++index) {
        value |= static_cast<std::uint64_t>(bytes[index]) << (index * byte_bits);
      }
      memory_.write({.address = address, .size = count}, value);
      bytes = bytes.subspan(count);
      address += count;
    }
  } catch (...) {
    memory_.abort_instruction();
    throw;
  }
  memory_.commit_instruction();
}

}
