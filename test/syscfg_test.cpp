// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/spi.hpp"
#include "arm/peripherals/syscfg.hpp"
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
  if (!condition) { throw std::runtime_error("Independent AM1705 SYSCFG expectation failed"); }
}

template <typename Action> void rejected(Action action, std::string_view message) {
  try {
    action();
  } catch (const std::exception &error) {
    require(std::string_view(error.what()).contains(message));
    return;
  }
  throw std::runtime_error("Expected SYSCFG rejection");
}

void reset_samples() {
  constexpr std::uint32_t syscfg = 0x01c14000;
  constexpr lead_a1::MemoryAccess register_word{.address = 0x01c14020, .size = 4};
  constexpr std::uint16_t first_pins = 0x965d;
  constexpr std::uint16_t next_pins = 0x564e;
  lead_a1::Syscfg config;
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

void kicker_and_pad_mux() {
  constexpr std::uint32_t base = 0x01c14000;
  constexpr lead_a1::MemoryAccess kick0{.address = 0x01c14038, .size = 4};
  constexpr lead_a1::MemoryAccess kick1{.address = 0x01c1403c, .size = 4};
  constexpr lead_a1::MemoryAccess pinmux7{.address = 0x01c1413c, .size = 4};
  constexpr lead_a1::MemoryAccess pinmux8{.address = 0x01c14140, .size = 4};
  constexpr lead_a1::MemoryAccess pinmux9{.address = 0x01c14144, .size = 4};
  constexpr std::uint32_t key0 = 0x83e70b13;
  constexpr std::uint32_t key1 = 0x95a4f1e0;
  constexpr std::uint32_t spi0_fields = 0x10111000;
  constexpr std::uint32_t spi1_clock_and_data = 0x111;
  constexpr std::uint16_t visible_outputs = 0x601;
  lead_a1::Syscfg config;
  lead_a1::Memory memory;
  memory.map_device({.address = base, .size = 0x1000, .name = "SYSCFG", .executable = false},
                    config);
  require(memory.read(pinmux7) == 0 && config.spi_output_mask(0) == 0 &&
          config.spi_output_mask(1) == 0);
  const auto locked = [&] {
    rejected([&] { memory.write(pinmux7, spi0_fields); }, "while KICK protection is locked");
  };
  locked();
  memory.write(kick1, key1);
  memory.write(kick0, key0);
  locked();
  memory.begin_instruction();
  memory.write(kick1, key1);
  memory.write(pinmux7, spi0_fields);
  require(memory.read(pinmux7) == spi0_fields && config.spi_output_mask(0) == 0);
  memory.abort_instruction();
  locked();
  memory.write(kick1, key1);
  memory.begin_instruction();
  memory.write(pinmux7, spi0_fields);
  memory.write(pinmux8, spi1_clock_and_data);
  memory.write(pinmux9, 1);
  memory.commit_instruction();
  require(config.spi_output_mask(0) == visible_outputs &&
          config.spi_output_mask(1) == visible_outputs);
  constexpr std::uint32_t spi0_cs0_as_gpio = 0x80111000;
  memory.write(pinmux7, spi0_cs0_as_gpio);
  constexpr std::uint16_t clock_and_data = 0x600;
  require(config.spi_output_mask(0) == clock_and_data);
  memory.write(kick1, 0);
  locked();
  require(memory.read(kick0) == key0 && memory.read(kick1) == 0 &&
          memory.read(pinmux7) == spi0_cs0_as_gpio);
  config.latch(5);
  require(memory.read(kick0) == 0 && config.spi_output_mask(0) == 0 &&
          config.spi_output_mask(1) == 0);
  locked();
}

void spi_output_gate_keeps_inputs() {
  lead_a1::Spi master({.chip_selects = 3, .previous_hold = false});
  constexpr lead_a1::MemoryAccess pinfunction{.address = 0x14, .size = 4};
  constexpr lead_a1::MemoryAccess control{.address = 4, .size = 4};
  constexpr lead_a1::MemoryAccess pininput{.address = 0x1c, .size = 4};
  constexpr std::uint32_t enabled_master = 0x01000003;
  constexpr std::uint16_t cs0_clock_simo_somi = 0xe01;
  constexpr std::uint16_t all_sampled_pads = 0xf03;
  constexpr std::uint16_t somi = 0x800;
  constexpr std::uint16_t driven_before_mux = 0x601;
  master.write({.address = 0, .size = 4}, 1);
  master.write(pinfunction, cs0_clock_simo_somi);
  master.write(control, enabled_master);
  require((master.pins() == lead_a1::SpiPins{.enabled = driven_before_mux, .high = 1}));
  master.sample_pins({.enabled = all_sampled_pads, .high = somi});
  master.set_output_pad_mask(0);
  require(master.pins() == lead_a1::SpiPins{});
  require(master.read(pininput) == somi && master.read(pinfunction) == cs0_clock_simo_somi);
  master.set_output_pad_mask(1);
  require((master.pins() == lead_a1::SpiPins{.enabled = 1, .high = 1}));
}

}

int main() try {
  reset_samples();
  decode_modes();
  kicker_and_pad_mux();
  spi_output_gate_keeps_inputs();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
