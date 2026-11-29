// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/psc.hpp"

#include "common/memory.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t ptcmd = 0x120;
constexpr std::uint32_t ptstat = 0x128;
constexpr std::uint32_t mdstat_base = 0x800;
constexpr std::uint32_t mdctl_base = 0xa00;
constexpr unsigned int word_bytes = 4;

unsigned int spi_module(PscInstance instance) {
  switch (instance) {
    case PscInstance::psc0: return 4;
    case PscInstance::psc1: return 10;
    default: throw std::invalid_argument("Invalid AM1705 PSC instance");
  }
}

std::uint64_t module_status(ModuleState state) {
  constexpr std::uint64_t clock_out = 0x1000;
  constexpr std::uint64_t reset_released = 0x400;
  constexpr std::uint64_t fixed_bits = 0xb00;
  const bool clocked = state == ModuleState::enabled || state == ModuleState::sync_reset;
  const bool released = state == ModuleState::enabled || state == ModuleState::disabled;
  return fixed_bits | (clocked ? clock_out : 0) | (released ? reset_released : 0) |
         static_cast<std::uint64_t>(state);
}

}

Psc::Psc(PscInstance instance, std::optional<std::uint32_t> idle_ptcmd_sample)
    : spi_module_(spi_module(instance)), idle_ptcmd_sample_(idle_ptcmd_sample) {}

void Psc::complete_transition() {
  if (pending_ || !current_.in_transition) {
    throw std::logic_error("PSC requires a committed, active transition to complete");
  }
  current_.applied = current_.requested;
  current_.in_transition = false;
}

std::uint64_t Psc::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Unsupported PSC register read"); }
  const auto &state = pending_ ? *pending_ : current_;
  const auto module_offset = spi_module_ * word_bytes;
  if (access.address == ptstat) { return state.in_transition ? 1 : 0; }
  if (access.address == ptcmd) {
    if (state.in_transition || !idle_ptcmd_sample_) {
      throw std::runtime_error("Unqualified PSC PTCMD readback");
    }
    return *idle_ptcmd_sample_;
  }
  if (access.address == mdctl_base + module_offset) {
    return static_cast<std::uint64_t>(state.requested);
  }
  if (access.address == mdstat_base + module_offset) {
    if (state.in_transition) { throw std::runtime_error("Unqualified PSC transition MDSTAT code"); }
    return module_status(state.applied);
  }
  throw std::runtime_error("Unsupported PSC register read");
}

void Psc::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Unsupported PSC register write"); }
  auto &state = pending_ ? *pending_ : current_;
  if (access.address == ptcmd) {
    if (value == 0) { return; }
    if (value != 1 || state.in_transition) {
      throw std::runtime_error("Unsupported or overlapping PSC PTCMD transition");
    }
    state.in_transition = state.requested != state.applied;
    return;
  }
  if (access.address != mdctl_base + (spi_module_ * word_bytes)) {
    throw std::runtime_error("Unsupported PSC register write");
  }
  if (state.in_transition || value > static_cast<std::uint64_t>(ModuleState::enabled)) {
    throw std::runtime_error("Unsupported or overlapping PSC MDCTL update");
  }
  state.requested = static_cast<ModuleState>(value);
}

void Psc::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested PSC transaction"); }
  pending_ = current_;
}

void Psc::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Psc::abort_instruction() noexcept {
  pending_.reset();
}

}
