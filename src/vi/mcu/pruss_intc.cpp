// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pruss_intc.hpp"

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <bit>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t ger = 0x10;
constexpr std::uint32_t sisr = 0x20;
constexpr std::uint32_t sicr = 0x24;
constexpr std::uint32_t eisr = 0x28;
constexpr std::uint32_t eicr = 0x2c;
constexpr std::uint32_t hieisr = 0x34;
constexpr std::uint32_t hidisr = 0x38;
constexpr std::uint32_t srsr = 0x200;
constexpr std::uint32_t secr = 0x280;
constexpr std::uint32_t cmr_base = 0x400;
constexpr std::uint32_t hmr_base = 0x800;
constexpr std::uint32_t hipir_base = 0x900;
constexpr std::uint32_t sipr_base = 0xd00;
constexpr std::uint32_t sitr_base = 0xd80;
constexpr std::uint32_t hier = 0x1500;
constexpr unsigned int word_bytes = 4;
constexpr unsigned int bits_per_byte = 8;
constexpr std::uint64_t host_field_mask = 0xf;
constexpr std::uint32_t no_event = 0x80000000;

template <typename T> T known(std::optional<T> value) {
  if (!value) { throw std::runtime_error("Unqualified PRUSS INTC register readback"); }
  return *value;
}

void update_index(std::optional<std::uint64_t> &bits,
                  unsigned int index,
                  unsigned int count,
                  bool set) {
  if (index >= count) { throw std::runtime_error("Invalid PRUSS INTC index"); }
  const auto mask = std::uint64_t{1} << index;
  const auto value = known(bits);
  bits = set ? value | mask : value & ~mask;
}

std::uint32_t map_word(std::span<const std::optional<std::uint8_t>> bytes) {
  std::uint32_t value{};
  for (unsigned int byte = 0; byte < word_bytes; ++byte) {
    value |= static_cast<std::uint32_t>(known(bytes[byte])) << (byte * bits_per_byte);
  }
  return value;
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
    current_.raw_status = 0;
    current_.event_enable = 0;
    current_.host_enable = 0;
    current_.channel_map.fill(0);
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

void PrussIntc::pulse(unsigned int event) {
  if (pending_) { throw std::logic_error("PRUSS event during an active instruction"); }
  if (module_ == ModuleState::enabled) {
    update_index(current_.raw_status, event, event_count, true);
  }
}

std::uint32_t PrussIntc::prioritized(const State &state, unsigned int host) {
  auto active = known(state.raw_status) & known(state.event_enable);
  auto best_channel = host_count;
  auto selected = no_event;
  while (active != 0) {
    const auto event = static_cast<unsigned int>(std::countr_zero(active));
    active &= active - 1;
    const auto channel = known(state.channel_map[event]);
    if (channel < best_channel && known(state.host_map[channel]) == host) {
      best_channel = channel;
      selected = event;
    }
  }
  return selected;
}

bool PrussIntc::host_asserted(unsigned int host) const {
  if (host >= host_count) { throw std::runtime_error("Invalid PRUSS INTC host index"); }
  return module_ == ModuleState::enabled && known(current_.global_enable) &&
         (known(current_.host_enable) & (std::uint64_t{1} << host)) != 0 &&
         prioritized(current_, host) != no_event;
}

std::uint64_t PrussIntc::read(MemoryAccess access) {
  require_enabled();
  const auto &state = pending_ ? *pending_ : current_;
  if (access.size == 1) {
    if (access.address >= cmr_base && access.address < cmr_base + event_count) {
      return known(state.channel_map[access.address - cmr_base]);
    }
    if (access.address >= hmr_base && access.address < hmr_base + host_map_bytes) {
      return known(state.host_map[access.address - hmr_base]);
    }
  }
  if (access.size == word_bytes && access.address % word_bytes == 0) {
    return read_word(state, access.address);
  }
  throw std::runtime_error("Unsupported PRUSS INTC register read");
}

std::uint64_t PrussIntc::read_word(const State &state, std::uint32_t address) {
  if (address >= cmr_base && address < cmr_base + event_count) {
    return map_word(std::span(state.channel_map).subspan(address - cmr_base, word_bytes));
  }
  if (address >= hmr_base && address < hmr_base + host_map_bytes) {
    return map_word(std::span(state.host_map).subspan(address - hmr_base, word_bytes));
  }
  if (address >= hipir_base && address < hipir_base + (host_count * word_bytes)) {
    return prioritized(state, (address - hipir_base) / word_bytes);
  }
  constexpr unsigned int word_bits = word_bytes * bits_per_byte;
  switch (address) {
    case ger: return known(state.global_enable) ? 1U : 0U;
    case sisr:
    case sicr:
    case eisr:
    case eicr:
    case hieisr:
    case hidisr: return 0;
    case srsr: return static_cast<std::uint32_t>(known(state.raw_status));
    case srsr + word_bytes: return known(state.raw_status) >> word_bits;
    case secr:
      return static_cast<std::uint32_t>(known(state.raw_status) & known(state.event_enable));
    case secr + word_bytes:
      return (known(state.raw_status) & known(state.event_enable)) >> word_bits;
    case hier: return known(state.host_enable);
    case sipr_base: return known(state.polarity[0]);
    case sipr_base + word_bytes: return known(state.polarity[1]);
    case sitr_base: return known(state.type[0]);
    case sitr_base + word_bytes: return known(state.type[1]);
    default: break;
  }
  throw std::runtime_error("Unsupported PRUSS INTC register read");
}

void PrussIntc::write(MemoryAccess access, std::uint64_t value) {
  require_enabled();
  auto &state = pending_ ? *pending_ : current_;
  if (access.size == 1 && access.address >= cmr_base && access.address < cmr_base + event_count) {
    if (value >= host_count) { throw std::runtime_error("Invalid PRUSS INTC channel"); }
    state.channel_map[access.address - cmr_base] = static_cast<std::uint8_t>(value);
    return;
  }
  if (access.size == 1 && access.address >= hmr_base &&
      access.address < hmr_base + host_map_bytes &&
      value <= std::numeric_limits<std::uint8_t>::max()) {
    const auto lane = access.address - hmr_base;
    if (lane >= host_count) {
      // Original code writes these reserved HMR2 bytes. Their readback is unknown.
      state.host_map[lane].reset();
      return;
    }
    if (value > host_field_mask) { throw std::runtime_error("Unsupported PRUSS INTC HMR bits"); }
    state.host_map[lane] = static_cast<std::uint8_t>(value);
    return;
  }
  if (access.size == word_bytes && value <= std::numeric_limits<std::uint32_t>::max()) {
    write_word(state, access, static_cast<std::uint32_t>(value));
    return;
  }
  throw std::runtime_error("Unsupported PRUSS INTC register write");
}

void PrussIntc::write_word(State &state, MemoryAccess access, std::uint32_t value) {
  switch (access.address) {
    case ger:
      if (value > 1) { throw std::runtime_error("Unsupported PRUSS INTC GER bits"); }
      state.global_enable = value != 0;
      return;
    case sisr: update_index(state.raw_status, value, event_count, true); return;
    case sicr: update_index(state.raw_status, value, event_count, false); return;
    case eisr: update_index(state.event_enable, value, event_count, true); return;
    case eicr: update_index(state.event_enable, value, event_count, false); return;
    case hieisr: update_index(state.host_enable, value, host_count, true); return;
    case hidisr: update_index(state.host_enable, value, host_count, false); return;
    case sipr_base: state.polarity[0] = value; return;
    case sipr_base + word_bytes: state.polarity[1] = value; return;
    case sitr_base: state.type[0] = value; return;
    case sitr_base + word_bytes: state.type[1] = value; return;
    default: break;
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
