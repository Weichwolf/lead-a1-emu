// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/psc.hpp"

#include "vi/memory.hpp"

#include <algorithm>
#include <cstddef>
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
constexpr unsigned int pru_module = 13;
constexpr unsigned int ehrpwm_module = 17;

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

Psc::Psc(PscInstance instance,
         std::optional<std::uint32_t> idle_ptcmd_sample,
         PscModuleStates initial)
    : spi_module_(spi_module(instance)),
      is_psc0_(instance == PscInstance::psc0),
      idle_ptcmd_sample_(idle_ptcmd_sample),
      current_{.modules = {Module{.requested = initial.spi, .applied = initial.spi},
                           Module{.requested = initial.pru, .applied = initial.pru},
                           Module{.requested = initial.ehrpwm, .applied = initial.ehrpwm}}} {
  if (initial.spi > ModuleState::enabled || initial.pru > ModuleState::enabled ||
      initial.ehrpwm > ModuleState::enabled ||
      (!is_psc0_ && (initial.pru != ModuleState::reset_disabled ||
                     initial.ehrpwm != ModuleState::reset_disabled))) {
    throw std::invalid_argument("Invalid PSC initial module states");
  }
}

std::optional<ModuleState> Psc::pru_state() const {
  if (!is_psc0_) { return {}; }
  return current_.modules[1].applied;
}

std::optional<ModuleState> Psc::ehrpwm_state() const {
  if (!is_psc0_) { return {}; }
  return current_.modules[2].applied;
}

std::optional<std::size_t> Psc::module_index(MemoryAccess access, std::uint32_t base) const {
  if (access.address == base + (spi_module_ * word_bytes)) { return 0; }
  if (is_psc0_ && access.address == base + (pru_module * word_bytes)) { return 1; }
  if (is_psc0_ && access.address == base + (ehrpwm_module * word_bytes)) { return 2; }
  return {};
}

void Psc::complete_transition() {
  if (pending_ || !current_.in_transition) {
    throw std::logic_error("PSC requires a committed, active transition to complete");
  }
  for (auto &module : current_.modules) { module.applied = module.requested; }
  current_.in_transition = false;
}

std::uint64_t Psc::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Unsupported PSC register read"); }
  const auto &state = pending_ ? *pending_ : current_;
  if (access.address == ptstat) { return state.in_transition ? 1 : 0; }
  if (access.address == ptcmd) {
    if (state.in_transition || !idle_ptcmd_sample_) {
      throw std::runtime_error("Unqualified PSC PTCMD readback");
    }
    return *idle_ptcmd_sample_;
  }
  if (const auto index = module_index(access, mdctl_base)) {
    return static_cast<std::uint64_t>(state.modules[*index].requested);
  }
  if (const auto index = module_index(access, mdstat_base)) {
    const auto &module = state.modules[*index];
    if (state.in_transition && module.transitioning()) {
      throw std::runtime_error("Unqualified PSC transition MDSTAT code");
    }
    return module_status(module.applied);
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
    state.in_transition = std::ranges::any_of(state.modules, &Module::transitioning);
    return;
  }
  const auto index = module_index(access, mdctl_base);
  if (!index) { throw std::runtime_error("Unsupported PSC register write"); }
  if (state.in_transition || value > static_cast<std::uint64_t>(ModuleState::enabled)) {
    throw std::runtime_error("Unsupported or overlapping PSC MDCTL update");
  }
  state.modules[*index].requested = static_cast<ModuleState>(value);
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
