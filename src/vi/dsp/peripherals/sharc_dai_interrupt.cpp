// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/peripherals/sharc_dai_interrupt.hpp"

#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/memory.hpp"

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace lead_a1 {
namespace {

constexpr unsigned int idp_dma_source = 10;
constexpr unsigned int bytes_per_word = 4;

enum class Register : std::uint8_t {
  falling = 0,
  rising = 1,
  priority = 4,
  high = 8,
  low = 9,
  shadow_high = 12,
  shadow_low = 13
};

Register register_at(MemoryAccess access) {
  if (access.size != bytes_per_word || access.address % bytes_per_word != 0 ||
      access.address >= bytes_per_word * SharcDaiInterrupt::word_count) {
    throw std::runtime_error("Invalid DAI interrupt register width or offset");
  }
  return static_cast<Register>(access.address / bytes_per_word);
}

}

SharcDaiInterrupt::SharcDaiInterrupt(SharcPower &power, SharcDaiInterruptState initial)
    : power_(power), current_(initial) {}

SharcDaiInterruptState SharcDaiInterrupt::state() const {
  if (staged_) { throw std::logic_error("DAI interrupt state during active transaction"); }
  return current_;
}

void SharcDaiInterrupt::complete_idp_dma(std::uint8_t channels) noexcept {
  const auto events = (std::uint32_t{channels} << idp_dma_source) & current_.rising;
  const auto high = events & current_.priority;
  const auto low = events & ~current_.priority;
  current_.high |= high;
  current_.low |= low;
  if (staged_) {
    // A new event wins over a simultaneous latch clear, even for the same bit.
    staged_->high_events |= high;
    staged_->low_events |= low;
  }
}

std::uint64_t SharcDaiInterrupt::read(MemoryAccess access) {
  require_clock();
  auto &state = working();
  switch (register_at(access)) {
    case Register::falling: return state.falling;
    case Register::rising: return state.rising;
    case Register::priority: return state.priority;
    case Register::high: return std::exchange(state.high, 0);
    case Register::low: return std::exchange(state.low, 0);
    case Register::shadow_high: return state.high;
    case Register::shadow_low: return state.low;
    default: throw std::runtime_error("Unmapped DAI interrupt register read");
  }
}

void SharcDaiInterrupt::write(MemoryAccess access, std::uint64_t value) {
  require_clock();
  if (value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Oversized DAI interrupt register write");
  }
  const auto word = static_cast<std::uint32_t>(value);
  auto &state = working();
  switch (register_at(access)) {
    case Register::falling: state.falling = word; return;
    case Register::rising: state.rising = word; return;
    case Register::priority: state.priority = word; return;
    case Register::high:
    case Register::low:
    case Register::shadow_high:
    case Register::shadow_low: throw std::runtime_error("DAI interrupt latch is read-only");
    default: throw std::runtime_error("Unmapped DAI interrupt register write");
  }
}

void SharcDaiInterrupt::begin_instruction() {
  if (staged_) { throw std::logic_error("Nested DAI interrupt transaction"); }
  staged_ = Transaction{.registers = current_};
}

void SharcDaiInterrupt::commit_instruction() noexcept {
  if (staged_) {
    current_ = staged_->registers;
    current_.high |= staged_->high_events;
    current_.low |= staged_->low_events;
  }
  staged_.reset();
}

void SharcDaiInterrupt::abort_instruction() noexcept {
  staged_.reset();
}

void SharcDaiInterrupt::require_clock() const {
  if (!power_.enabled(SharcClockGate::dai)) {
    throw std::runtime_error("DAI interrupt controller clock is stopped");
  }
}

SharcDaiInterruptState &SharcDaiInterrupt::working() {
  return staged_ ? staged_->registers : current_;
}

}
