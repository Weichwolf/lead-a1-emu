// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/boot_config.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace {

void require(bool condition) {
  if (!condition) { throw std::runtime_error("Independent AM1705 BOOTCFG expectation failed"); }
}

template <typename Action> void rejected(Action action, std::string_view message) {
  try {
    action();
  } catch (const std::exception &error) {
    require(std::string_view(error.what()).contains(message));
    return;
  }
  throw std::runtime_error("Expected BOOTCFG rejection");
}

void reset_samples() {
  constexpr std::uint32_t syscfg = 0x01c14000;
  constexpr lead_a1::MemoryAccess register_word{.address = 0x01c14020, .size = 4};
  constexpr std::uint16_t first_pins = 0x965d;
  constexpr std::uint16_t next_pins = 0x564e;
  lead_a1::BootConfig config(std::nullopt);
  lead_a1::Memory memory;
  memory.map_device({.address = syscfg, .size = 0x1000, .name = "SYSCFG", .executable = false},
                    config);
  rejected([&] { static_cast<void>(memory.read(register_word)); }, "Unknown BOOTCFG reset pin");
  config.latch(first_pins);
  memory.begin_instruction();
  require(memory.read(register_word) == first_pins);
  rejected([&] { config.latch(next_pins); }, "active instruction");
  rejected([&] { memory.write(register_word, 0); }, "read-only");
  memory.abort_instruction();
  require(memory.read(register_word) == first_pins);
  config.latch(next_pins);
  memory.begin_instruction();
  require(memory.read(register_word) == next_pins);
  memory.commit_instruction();
  rejected([&] { static_cast<void>(memory.read({.address = register_word.address, .size = 2})); },
           "Unsupported SYSCFG register read");
  rejected([&] { memory.write({.address = syscfg, .size = 4}, 0); },
           "Unsupported SYSCFG register write");
  config.latch(0);
  require(memory.read(register_word) == 0);
  config.latch(std::nullopt);
  rejected([&] { static_cast<void>(memory.read(register_word)); }, "Unknown BOOTCFG reset pin");
}

void decode_modes() {
  constexpr std::array<std::uint16_t, 4> spi0{0x0005, 0x000d, 0xff7d, 0x5105};
  constexpr std::array<std::uint16_t, 4> spi1{0x0006, 0x000e, 0xef7e, 0xf106};
  // I2C, NOR, HPI, SPI EEPROM, NAND and the two SPI slave-boot modes.
  constexpr std::array<std::uint16_t, 9> other{
      0x0000, 0x0001, 0x0002, 0x0003, 0x0004, 0x000c, 0x0007, 0x0081, 0x0089};
  for (const auto pins : spi0) { require(lead_a1::spi_flash_boot_controller(pins) == 0); }
  for (const auto pins : spi1) { require(lead_a1::spi_flash_boot_controller(pins) == 1); }
  for (const auto pins : other) { require(!lead_a1::spi_flash_boot_controller(pins)); }
}

}

int main() try {
  reset_samples();
  decode_modes();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
