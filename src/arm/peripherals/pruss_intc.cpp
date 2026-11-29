// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/pruss_intc.hpp"

#include "arm/peripherals/psc.hpp"
#include "common/memory.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t ger = 0x10;
constexpr std::uint32_t hmr_base = 0x800;
constexpr std::uint32_t sipr_base = 0xd00;
constexpr std::uint32_t sitr_base = 0xd80;
constexpr unsigned int word_bytes = 4;
constexpr unsigned int bits_per_byte = 8;
constexpr unsigned int defined_host_lanes = 10;
constexpr std::uint64_t host_field_mask = 0xf;

template <typename T> T known(std::optional<T> value) {
  if (!value) { throw std::runtime_error("Unqualified PRUSS INTC register readback"); }
  return *value;
}

}

PrussIntc::PrussIntc(ModuleState initial) {
  set_module_state(initial);
}

void PrussIntc::set_module_state(ModuleState state) {
  if (pending_) { throw std::logic_error("PRUSS INTC power change during an active instruction"); }
  if (state > ModuleState::enabled) { throw std::invalid_argument("Invalid PRUSS module state"); }
  if (state == module_) { return; }
  if (state == ModuleState::sync_reset || state == ModuleState::reset_disabled) {
    current_ = {};
    current_.global_enable = false;
    current_.host_map.fill(0);
    current_.type.fill(0);
  }
  module_ = state;
}

void PrussIntc::require_enabled() const {
  if (module_ != ModuleState::enabled) {
    throw std::runtime_error("PRUSS INTC access while PSC0 holds the module unavailable");
  }
}

std::uint64_t PrussIntc::read(MemoryAccess access) {
  require_enabled();
  const auto &state = pending_ ? *pending_ : current_;
  if (access.address >= hmr_base && access.address < hmr_base + host_map_bytes) {
    const auto lane = access.address - hmr_base;
    if (access.size == 1) { return known(state.host_map[lane]); }
    if (access.size == word_bytes && lane % word_bytes == 0) {
      std::uint32_t value{};
      for (unsigned int byte = 0; byte < word_bytes; ++byte) {
        value |= static_cast<std::uint32_t>(known(state.host_map[lane + byte]))
                 << (byte * bits_per_byte);
      }
      return value;
    }
  }
  if (access.size == word_bytes) {
    switch (access.address) {
      case ger: return known(state.global_enable) ? 1 : 0;
      case sipr_base: return known(state.polarity[0]);
      case sipr_base + word_bytes: return known(state.polarity[1]);
      case sitr_base: return known(state.type[0]);
      case sitr_base + word_bytes: return known(state.type[1]);
      default: break;
    }
  }
  throw std::runtime_error("Unsupported PRUSS INTC register read");
}

void PrussIntc::write(MemoryAccess access, std::uint64_t value) {
  require_enabled();
  auto &state = pending_ ? *pending_ : current_;
  if (access.size == 1 && access.address >= hmr_base &&
      access.address < hmr_base + host_map_bytes &&
      value <= std::numeric_limits<std::uint8_t>::max()) {
    const auto lane = access.address - hmr_base;
    if (lane >= defined_host_lanes) {
      // Original code writes these reserved HMR2 bytes. Their readback is unknown.
      state.host_map[lane].reset();
      return;
    }
    if (value > host_field_mask) { throw std::runtime_error("Unsupported PRUSS INTC HMR bits"); }
    state.host_map[lane] = static_cast<std::uint8_t>(value);
    return;
  }
  if (access.size == word_bytes && value <= std::numeric_limits<std::uint32_t>::max()) {
    const auto word = static_cast<std::uint32_t>(value);
    switch (access.address) {
      case ger:
        if (word > 1) { throw std::runtime_error("Unsupported PRUSS INTC GER bits"); }
        state.global_enable = word != 0;
        return;
      case sipr_base: state.polarity[0] = word; return;
      case sipr_base + word_bytes: state.polarity[1] = word; return;
      case sitr_base: state.type[0] = word; return;
      case sitr_base + word_bytes: state.type[1] = word; return;
      default: break;
    }
  }
  throw std::runtime_error("Unsupported PRUSS INTC register write");
}

void PrussIntc::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested PRUSS INTC transaction"); }
  pending_ = current_;
}

void PrussIntc::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void PrussIntc::abort_instruction() noexcept {
  pending_.reset();
}

}
