// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/edma.hpp"

#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int word_bytes = 4;
constexpr std::uint32_t region_base = 0x340;
constexpr std::uint32_t region_stride = 8;
constexpr std::uint32_t queue_base = 0x240;
constexpr std::uint32_t queue_fields = 0x11111111;
constexpr std::uint32_t parameter_base = 0x4000;
constexpr std::uint32_t global_events = 0x1000;
constexpr std::uint32_t shadow_events = 0x2000;
constexpr std::uint32_t shadow_stride = 0x200;
constexpr std::uint32_t event_enable = 0x20;
constexpr std::uint32_t event_enable_clear = 0x28;
constexpr std::uint32_t event_enable_set = 0x30;

std::optional<std::size_t>
register_index(std::uint32_t address, std::uint32_t base, std::uint32_t stride, std::size_t count) {
  if (address >= base && (address - base) % stride == 0 && (address - base) / stride < count) {
    return (address - base) / stride;
  }
  return {};
}

void require_word(MemoryAccess access) {
  if (access.size != word_bytes || access.address % word_bytes != 0) {
    throw std::runtime_error("EDMA3 requires an aligned 32-bit access");
  }
}

}

Edma::EventView Edma::event_view(std::uint32_t address, const State &state) {
  if (address >= shadow_events && address < shadow_events + region_count * shadow_stride) {
    const auto relative = address - shadow_events;
    return {.offset = relative % shadow_stride,
            .mask = state.region_access[relative / shadow_stride]};
  }
  return {.offset = address - global_events, .mask = std::numeric_limits<std::uint32_t>::max()};
}

std::uint64_t Edma::read(MemoryAccess access) {
  require_word(access);
  const auto &state = pending_ ? *pending_ : current_;
  if (const auto index = register_index(access.address, region_base, region_stride, region_count)) {
    return state.region_access[*index];
  }
  if (const auto index =
          register_index(access.address, queue_base, word_bytes, queue_register_count)) {
    return state.queues[*index];
  }
  if (const auto index =
          register_index(access.address, parameter_base, word_bytes, parameter_words)) {
    const auto value = state.parameters[*index];
    if (!value) { throw std::runtime_error("Uninitialized EDMA3 PaRAM word"); }
    return *value;
  }
  if (access.address >= global_events) {
    const auto view = event_view(access.address, state);
    if (view.offset == event_enable) { return state.events_enabled & view.mask; }
  }
  throw std::runtime_error("Unsupported EDMA3 register read");
}

void Edma::write(MemoryAccess access, std::uint64_t value) {
  require_word(access);
  if (value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Oversized EDMA3 register write");
  }
  const auto word = static_cast<std::uint32_t>(value);
  auto &state = pending_ ? *pending_ : current_;
  if (const auto index = register_index(access.address, region_base, region_stride, region_count)) {
    state.region_access[*index] = word;
    return;
  }
  if (const auto index =
          register_index(access.address, queue_base, word_bytes, queue_register_count)) {
    if ((word & ~queue_fields) != 0) { throw std::runtime_error("Invalid EDMA3 event queue"); }
    state.queues[*index] = word;
    return;
  }
  if (const auto index =
          register_index(access.address, parameter_base, word_bytes, parameter_words)) {
    state.parameters[*index] = word;
    return;
  }
  if (access.address >= global_events) {
    const auto view = event_view(access.address, state);
    if (view.offset == event_enable_set) {
      state.events_enabled |= word & view.mask;
      return;
    }
    if (view.offset == event_enable_clear) {
      state.events_enabled &= ~(word & view.mask);
      return;
    }
  }
  throw std::runtime_error("Unsupported EDMA3 register write");
}

void Edma::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested EDMA3 instruction"); }
  pending_ = current_;
}

void Edma::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Edma::abort_instruction() noexcept {
  pending_.reset();
}

}
