// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/syscfg.hpp"

#include "arm/peripherals/spi_internal.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t bootcfg = 0x20;
constexpr std::uint32_t kick0 = 0x38;
constexpr std::uint32_t kick1 = 0x3c;
constexpr std::uint32_t key0 = 0x83e70b13;
constexpr std::uint32_t key1 = 0x95a4f1e0;
constexpr std::uint32_t pinmux7 = 0x13c;
constexpr std::uint32_t pinmux9 = 0x144;
constexpr unsigned int word_bytes = 4;

struct PinmuxOutput {
  unsigned int index;
  unsigned int shift;
  std::uint16_t mask;
};

// CS0, SCLK and SIMO (SPRUH93D Tables 10-29 through 10-31).
constexpr std::array spi0_routes{
    PinmuxOutput{.index = 0, .shift = 28, .mask = 1},
    PinmuxOutput{.index = 0, .shift = 20, .mask = detail::spi_clock_pin},
    PinmuxOutput{.index = 0, .shift = 16, .mask = detail::spi_output_pin}};
constexpr std::array spi1_routes{
    PinmuxOutput{.index = 2, .shift = 0, .mask = 1},
    PinmuxOutput{.index = 1, .shift = 8, .mask = detail::spi_clock_pin},
    PinmuxOutput{.index = 1, .shift = 4, .mask = detail::spi_output_pin}};
constexpr std::array spi_routes{spi0_routes, spi1_routes};

bool pinmux_offset(std::uint32_t offset) {
  return offset >= pinmux7 && offset <= pinmux9 && offset % word_bytes == 0;
}

}

Syscfg::Syscfg(std::optional<std::uint16_t> pins) : pins_(pins) {}

void Syscfg::latch(std::optional<std::uint16_t> pins) {
  if (pending_) { throw std::logic_error("SYSCFG reset event during an active instruction"); }
  pins_ = pins;
  current_ = {};
}

std::uint16_t Syscfg::spi_output_mask(unsigned int controller) const {
  if (controller >= spi_routes.size()) { throw std::out_of_range("Invalid SYSCFG SPI controller"); }
  std::uint16_t result{};
  for (const auto &route : spi_routes[controller]) {
    const auto function = (current_.pinmux[route.index] >> route.shift) & 0xf;
    if (function == 1) { result |= route.mask; }
  }
  return result;
}

std::uint64_t Syscfg::read(MemoryAccess access) {
  if (access.size != word_bytes) { throw std::runtime_error("Unsupported SYSCFG register read"); }
  const auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case bootcfg:
      if (!pins_) { throw std::runtime_error("Unknown BOOTCFG reset pin sample"); }
      return *pins_;
    case kick0: return state.kick0;
    case kick1: return state.kick1;
    default: break;
  }
  if (!pinmux_offset(access.address)) {
    throw std::runtime_error("Unsupported SYSCFG register read");
  }
  return state.pinmux[(access.address - pinmux7) / word_bytes];
}

void Syscfg::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != word_bytes) { throw std::runtime_error("Unsupported SYSCFG register write"); }
  auto &state = pending_ ? *pending_ : current_;
  switch (access.address) {
    case bootcfg: throw std::runtime_error("BOOTCFG is read-only");
    case kick0:
      state.kick0 = static_cast<std::uint32_t>(value);
      if (state.kick0 != key0) {
        state.protection = Protection::locked;
      } else if (state.protection == Protection::locked) {
        state.protection = Protection::first_key;
      }
      return;
    case kick1:
      state.kick1 = static_cast<std::uint32_t>(value);
      if (state.kick1 != key1) {
        state.protection = Protection::locked;
      } else if (state.protection == Protection::first_key) {
        state.protection = Protection::unlocked;
      }
      return;
    default: break;
  }
  if (!pinmux_offset(access.address)) {
    throw std::runtime_error("Unsupported SYSCFG register write");
  }
  if (state.protection != Protection::unlocked) {
    throw std::runtime_error("SYSCFG PINMUX write while KICK protection is locked");
  }
  state.pinmux[(access.address - pinmux7) / word_bytes] = static_cast<std::uint32_t>(value);
}

void Syscfg::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested SYSCFG transaction"); }
  pending_ = current_;
}

void Syscfg::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void Syscfg::abort_instruction() noexcept {
  pending_.reset();
}

std::optional<unsigned int> spi_flash_boot_controller(std::uint16_t pins) {
  constexpr std::uint16_t relevant_pins = 0x87; // BOOT[7], BOOT[2:0].
  switch (pins & relevant_pins) {
    case 5: return 0;
    case 6: return 1;
    default: return {};
  }
}

}
