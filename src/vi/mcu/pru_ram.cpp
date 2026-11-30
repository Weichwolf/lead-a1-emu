// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pru_ram.hpp"

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int word_bytes = 4;

}

PruRam::PruRam(const Psc &psc, std::size_t size) : psc_(psc) {
  memory_.map({.address = 0, .size = size, .name = "PRU RAM", .executable = false});
}

void PruRam::check_access(MemoryAccess access) const {
  if (psc_.pru_state() != ModuleState::enabled) {
    throw std::runtime_error("PRU RAM access while PSC0 holds the module unavailable");
  }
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

}
