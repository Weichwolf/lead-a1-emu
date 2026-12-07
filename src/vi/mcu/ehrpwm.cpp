// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/ehrpwm.hpp"

#include "vi/memory.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

// SPRUH93D sections 15.2.3, 15.2.5 and 15.4.
constexpr std::uint32_t tbctl = 0x00;
constexpr std::uint32_t tbcnt = 0x08;
constexpr std::uint32_t tbprd = 0x0a;
constexpr std::uint32_t cmpctl = 0x0e;
constexpr std::uint32_t cmpb = 0x14;
constexpr std::uint32_t aqctlb = 0x18;
constexpr std::uint16_t mode_mask = 3;
constexpr std::uint16_t freeze = 3;
constexpr std::uint16_t period_immediate = 1U << 3;
constexpr std::uint16_t compare_b_immediate = 1U << 6;
constexpr std::uint32_t compare_control_mask = 0x5f;
constexpr std::uint16_t clock_mask = 0x1f80;
constexpr unsigned int high_speed_divider_shift = 7;
constexpr unsigned int clock_divider_shift = 10;
constexpr unsigned int compare_action_shift = 8;
constexpr std::uint16_t action_mask = 3;
constexpr std::uint32_t output_b_actions = action_mask | (action_mask << compare_action_shift);
constexpr std::uint16_t set_high = 2;

}

void Ehrpwm::reset() {
  if (pending_) { throw std::logic_error("eHRPWM reset during an active access"); }
  current_ = {};
}

void Ehrpwm::advance(std::uint64_t input_clocks) {
  if (pending_) { throw std::logic_error("eHRPWM clocks during an active access"); }
  auto &state = current_;
  const auto control = static_cast<unsigned int>(state.time_control);
  const auto high_speed = (control >> high_speed_divider_shift) & 7U;
  const auto prescale = (high_speed == 0 ? 1U : high_speed * 2U)
                        << ((control >> clock_divider_shift) & 7U);
  const auto partial = state.phase + (input_clocks % prescale);
  const auto ticks = (input_clocks / prescale) + (partial / prescale);
  if (ticks == 0 || (state.time_control & mode_mask) == freeze) {
    state.phase = static_cast<std::uint32_t>(partial % prescale);
    return;
  }
  const auto zero_action = state.action_b & action_mask;
  const auto compare_action = (state.action_b >> compare_action_shift) & action_mask;
  if ((state.time_control & period_immediate) == 0 || state.counter > state.period ||
      (compare_action != 0 && (state.compare_control & compare_b_immediate) == 0)) {
    throw std::runtime_error("Unsupported active eHRPWM period or compare mode");
  }
  const std::uint32_t cycle = static_cast<std::uint32_t>(state.period) + 1;
  const auto last_event =
      [ticks, cycle, counter = state.counter](std::uint32_t at) -> std::optional<std::uint64_t> {
    if (at >= cycle) { return std::nullopt; }
    const auto first = at > counter ? at - counter : cycle - counter + at;
    if (ticks < first) { return std::nullopt; }
    return ticks - ((ticks - first) % cycle);
  };
  const auto zero = zero_action == 0 ? std::nullopt : last_event(0);
  const auto compare = compare_action == 0 ? std::nullopt : last_event(state.compare_b);
  // Counter compare B has priority over the zero event in up-count mode.
  if (compare && (!zero || *compare >= *zero)) {
    state.output_b = compare_action == set_high;
  } else if (zero) {
    state.output_b = zero_action == set_high;
  }
  state.counter = static_cast<std::uint16_t>((state.counter + (ticks % cycle)) % cycle);
  state.phase = static_cast<std::uint32_t>(partial % prescale);
}

std::uint64_t Ehrpwm::read(MemoryAccess access) {
  if (access.size != 2) { throw std::runtime_error("Unsupported eHRPWM register width"); }
  const auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case tbctl: return state.time_control;
    case tbcnt: return state.counter;
    case tbprd:
      if ((state.time_control & period_immediate) == 0) {
        throw std::runtime_error("Unsupported eHRPWM period shadow read");
      }
      return state.period;
    case cmpctl: return state.compare_control;
    case cmpb:
      if ((state.compare_control & compare_b_immediate) == 0) {
        throw std::runtime_error("Unsupported eHRPWM compare B shadow read");
      }
      return state.compare_b;
    case aqctlb: return state.action_b;
    default: throw std::runtime_error("Unsupported eHRPWM register read");
  }
}

void Ehrpwm::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != 2 || value > std::numeric_limits<std::uint16_t>::max()) {
    throw std::runtime_error("Unsupported eHRPWM register width");
  }
  auto &state = pending_ ? *pending_ : current_;
  const auto word = static_cast<std::uint16_t>(value);
  switch (access.address) {
    case tbctl:
      if ((word & ~(clock_mask | period_immediate | mode_mask)) != 0 ||
          ((word & mode_mask) != 0 && (word & mode_mask) != freeze)) {
        throw std::runtime_error("Unsupported eHRPWM time-base control");
      }
      if (((state.time_control ^ word) & clock_mask) != 0) { state.phase = 0; }
      state.time_control = word;
      return;
    case tbcnt: state.counter = word; return;
    case tbprd:
      if ((state.time_control & period_immediate) == 0) {
        throw std::runtime_error("Unsupported eHRPWM period shadow write");
      }
      state.period = word;
      return;
    case cmpctl:
      if ((word & ~compare_control_mask) != 0) {
        throw std::runtime_error("Unsupported eHRPWM compare control");
      }
      state.compare_control = word;
      return;
    case cmpb:
      if ((state.compare_control & compare_b_immediate) == 0) {
        throw std::runtime_error("Unsupported eHRPWM compare B shadow write");
      }
      state.compare_b = word;
      return;
    case aqctlb:
      if ((word & ~output_b_actions) != 0 || (word & action_mask) > set_high ||
          (word >> compare_action_shift) > set_high) {
        throw std::runtime_error("Unsupported eHRPWM output B action");
      }
      state.action_b = word;
      return;
    default: throw std::runtime_error("Unsupported eHRPWM register write");
  }
}

void Ehrpwm::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested eHRPWM access"); }
  pending_ = current_;
}

void Ehrpwm::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Ehrpwm::abort_instruction() noexcept {
  pending_.reset();
}

}
