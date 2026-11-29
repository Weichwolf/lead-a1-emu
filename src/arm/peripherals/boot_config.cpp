// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/boot_config.hpp"

#include "common/memory.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t bootcfg = 0x20;
constexpr unsigned int word_bytes = 4;

}

BootConfig::BootConfig(std::optional<std::uint16_t> pins) : pins_(pins) {}

void BootConfig::latch(std::optional<std::uint16_t> pins) {
  if (active_) { throw std::logic_error("BOOTCFG reset event during an active instruction"); }
  pins_ = pins;
}

std::uint64_t BootConfig::read(MemoryAccess access) {
  if (access.address != bootcfg || access.size != word_bytes) {
    throw std::runtime_error("Unsupported SYSCFG register read");
  }
  if (!pins_) { throw std::runtime_error("Unknown BOOTCFG reset pin sample"); }
  return *pins_;
}

void BootConfig::write(MemoryAccess access, std::uint64_t /*value*/) {
  if (access.address == bootcfg && access.size == word_bytes) {
    throw std::runtime_error("BOOTCFG is read-only");
  }
  throw std::runtime_error("Unsupported SYSCFG register write");
}

void BootConfig::begin_instruction() {
  if (active_) { throw std::logic_error("Nested BOOTCFG transaction"); }
  active_ = true;
}

void BootConfig::commit_instruction() noexcept {
  active_ = false;
}

void BootConfig::abort_instruction() noexcept {
  active_ = false;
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
