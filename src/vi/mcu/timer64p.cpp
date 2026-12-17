// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/timer64p.hpp"

#include "vi/memory.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t tim12 = 0x10;
constexpr std::uint32_t tim34 = 0x14;
constexpr std::uint32_t prd12 = 0x18;
constexpr std::uint32_t prd34 = 0x1c;
constexpr std::uint32_t tcr = 0x20;
constexpr std::uint32_t tgcr = 0x24;
constexpr unsigned int word_bytes = 4;
constexpr std::uint32_t enabled12 = 3U << 6;
constexpr std::uint32_t enabled34 = 3U << 22;
constexpr std::uint32_t continuous12 = 2U << 6;
constexpr std::uint32_t continuous34 = 2U << 22;
constexpr std::uint32_t tstat12 = 1;
constexpr std::uint32_t release12 = 1;
constexpr std::uint32_t release34 = 2;
constexpr std::uint32_t unchained = 4;
constexpr std::uint32_t mode_mask = 0xc;
constexpr unsigned int prescale_shift = 8;
constexpr unsigned int divide_down_shift = 12;
constexpr std::uint32_t nibble_mask = 0xf;
constexpr std::uint32_t divide_down_mask = nibble_mask << divide_down_shift;
constexpr std::uint32_t global_mask =
    divide_down_mask | (nibble_mask << prescale_shift) | mode_mask | release12 | release34;

void require_unchained(std::uint32_t global) {
  if ((global & mode_mask) != unchained) {
    throw std::runtime_error("Timer64P counter access requires dual 32-bit unchained mode");
  }
}

bool advance(std::uint32_t &counter, std::uint32_t period) {
  if (counter == period) {
    counter = 0;
    return false;
  }
  counter = static_cast<std::uint32_t>(std::uint64_t{counter} + 1);
  return counter == period;
}

std::optional<std::uint64_t> ticks_to_match(std::uint32_t counter, const std::uint32_t period) {
  if (counter != period) {
    constexpr auto wrap = std::uint64_t{1} << std::numeric_limits<std::uint32_t>::digits;
    return (std::uint64_t{period} + wrap - counter) % wrap;
  }
  if (period == 0) { return {}; }
  return std::uint64_t{period} + 1;
}

void advance_counter(std::uint32_t &counter, const std::uint32_t period, std::uint64_t ticks) {
  if (ticks == 0) { return; }
  if (counter == period) {
    counter = period == 0 ? 0 : static_cast<std::uint32_t>(ticks - 1);
  } else {
    counter = static_cast<std::uint32_t>(std::uint64_t{counter} + ticks);
  }
}

std::uint32_t divider_phase(std::uint32_t global) {
  return (global >> divide_down_shift) & nibble_mask;
}

std::uint32_t divider_period(std::uint32_t global) {
  return (global >> prescale_shift) & nibble_mask;
}

std::uint64_t first_divider_tick(std::uint32_t global) {
  return ((divider_period(global) + nibble_mask + 1 - divider_phase(global)) & nibble_mask) + 1;
}

}

bool Timer64p::State::running12() const noexcept {
  return (control & continuous12) != 0 && (global & release12) != 0;
}

bool Timer64p::State::running34() const noexcept {
  return (control & continuous34) != 0 && (global & release34) != 0;
}

bool Timer64p::clock_enabled() const noexcept {
  return current_.running12() || current_.running34();
}

std::optional<std::uint64_t> Timer64p::next_match() const noexcept {
  const auto &state = current_;
  auto next = state.running12() ? ticks_to_match(state.counter[0], state.period[0]) : std::nullopt;
  if (state.running34()) {
    const auto tick = ticks_to_match(state.counter[1], state.period[1]);
    if (tick) {
      const auto deadline =
          first_divider_tick(state.global) + ((*tick - 1) * (divider_period(state.global) + 1));
      next = std::min(next.value_or(deadline), deadline);
    }
  }
  return next;
}

bool Timer64p::advance_quiet(std::uint64_t clocks) noexcept {
  if (pending_) { return false; }
  if (clocks == 0) { return true; }
  if (const auto next = next_match(); next && clocks >= *next) { return false; }
  auto &state = current_;
  state.output12 = false;
  if (state.running12()) { advance_counter(state.counter[0], state.period[0], clocks); }
  if (state.running34()) {
    const auto first = first_divider_tick(state.global);
    const auto reload = divider_period(state.global) + 1;
    const auto following = clocks >= first ? ((clocks - first) / reload) + 1 : 0;
    const auto phase = clocks >= first ? (clocks - first) % reload
                                       : (divider_phase(state.global) + clocks) & nibble_mask;
    state.global = (state.global & ~divide_down_mask) |
                   (static_cast<std::uint32_t>(phase) << divide_down_shift);
    advance_counter(state.counter[1], state.period[1], following);
  }
  return true;
}

TimerMatches Timer64p::clock() {
  if (pending_) { throw std::logic_error("Timer64P edge during an active instruction"); }
  auto &state = current_;
  state.output12 = state.running12() && advance(state.counter[0], state.period[0]);
  bool match34 = false;
  if (state.running34()) {
    const auto prescale = divider_period(state.global);
    const auto divider = divider_phase(state.global);
    const auto next = divider == prescale ? 0U : (divider + 1U) & nibble_mask;
    state.global = (state.global & ~divide_down_mask) | (next << divide_down_shift);
    if (divider == prescale) { match34 = advance(state.counter[1], state.period[1]); }
  }
  return {.timer12 = state.output12, .timer34 = match34};
}

std::uint64_t Timer64p::read(MemoryAccess access) {
  const auto &state = pending_ ? *pending_ : current_;
  if (access.size == word_bytes) {
    switch (access.address) {
      case tim12:
      case tim34:
        require_unchained(state.global);
        return state.counter[(access.address - tim12) / word_bytes];
      case prd12:
      case prd34: return state.period[(access.address - prd12) / word_bytes];
      case tcr: return state.control | (state.output12 ? tstat12 : 0U);
      case tgcr: return state.global;
      default: break;
    }
  }
  throw std::runtime_error("Unsupported Timer64P register read");
}

void Timer64p::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes || value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Unsupported Timer64P register write width or value");
  }
  auto &state = pending_ ? *pending_ : current_;
  const auto word = static_cast<std::uint32_t>(value);
  switch (access.address) {
    case tim12:
    case tim34:
      require_unchained(state.global);
      state.counter[(access.address - tim12) / word_bytes] = word;
      return;
    case prd12:
    case prd34: state.period[(access.address - prd12) / word_bytes] = word; return;
    case tcr:
      if ((word & ~(continuous12 | continuous34 | tstat12)) != 0) {
        throw std::runtime_error("Unsupported Timer64P control bits or enable mode");
      }
      if ((word & (enabled12 | enabled34)) != 0) { require_unchained(state.global); }
      state.control = word & ~tstat12;
      return;
    case tgcr:
      if ((word & ~global_mask) != 0 || (word & mode_mask) > unchained) {
        throw std::runtime_error("Unsupported Timer64P global control bits or mode");
      }
      if (state.control != 0) { require_unchained(word); }
      state.global = word;
      return;
    default: throw std::runtime_error("Unsupported Timer64P register write");
  }
}

void Timer64p::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested Timer64P transaction"); }
  pending_ = current_;
}

void Timer64p::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Timer64p::abort_instruction() noexcept {
  pending_.reset();
}

}
