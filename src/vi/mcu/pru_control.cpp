// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pru_control.hpp"

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int word_bytes = 4;
constexpr std::uint32_t status_register = 4;
constexpr std::uint32_t enable = 1U << 1;
constexpr std::uint32_t counter_enable = 1U << 3;
constexpr std::uint32_t run_state = 1U << 15;

}

void PruControl::set_module_state(ModuleState state) {
  if (pending_) { throw std::logic_error("PRU power change during an active instruction"); }
  if (state == module_) { return; }
  if (state == ModuleState::sync_reset || state == ModuleState::reset_disabled) {
    control_ = software_reset_n;
    pc_ = 0;
  }
  if (state != ModuleState::enabled) { running_ = false; }
  module_ = state;
}

bool PruControl::reset_pending() const noexcept {
  return module_ == ModuleState::enabled && (control_ & software_reset_n) == 0;
}

void PruControl::complete_reset() noexcept {
  if (reset_pending()) {
    control_ |= software_reset_n;
    pc_ = 0;
  }
}

bool PruControl::instruction_enabled() const noexcept {
  constexpr auto required = software_reset_n | enable;
  return module_ == ModuleState::enabled && (control_ & required) == required;
}

void PruControl::retire(std::uint16_t pc, bool halted) noexcept {
  pc_ = pc;
  running_ = !halted;
  if (halted) { control_ &= ~enable; }
}

void PruControl::require_enabled() const {
  if (module_ != ModuleState::enabled) {
    throw std::runtime_error("PRU control access while PSC0 holds the module unavailable");
  }
}

std::uint64_t PruControl::read(MemoryAccess access) {
  require_enabled();
  if (access.size == word_bytes && access.address == 0) {
    return pending_.value_or(control_) | (running_ ? run_state : 0);
  }
  if (access.size == word_bytes && access.address == status_register) { return pc_; }
  throw std::runtime_error("Unsupported PRU register read");
}

void PruControl::write(MemoryAccess access, std::uint64_t value) {
  require_enabled();
  constexpr std::uint64_t write_mask = software_reset_n | enable | counter_enable;
  if (access.size != word_bytes || access.address != 0 ||
      (value & ~(write_mask | run_state)) != 0) {
    throw std::runtime_error("Unsupported PRU register write");
  }
  const auto control = static_cast<std::uint32_t>(value & write_mask);
  if (pending_) {
    pending_ = control;
  } else {
    apply(control);
  }
}

void PruControl::apply(std::uint32_t control) noexcept {
  control_ = control;
  if (!instruction_enabled()) { running_ = false; }
}

void PruControl::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested PRU control transaction"); }
  pending_ = control_;
}

void PruControl::commit_instruction() noexcept {
  if (pending_) { apply(*pending_); }
  pending_.reset();
}

void PruControl::abort_instruction() noexcept {
  pending_.reset();
}

}
