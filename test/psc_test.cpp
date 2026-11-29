// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/psc.hpp"
#include "arm/peripherals/spi.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {

using lead_a1::ModuleState;

void require(bool condition) {
  if (!condition) { throw std::runtime_error("Independent PSC expectation failed"); }
}

template <typename Action> void rejected(Action action, std::string_view message) {
  try {
    action();
  } catch (const std::exception &error) {
    require(std::string_view(error.what()).contains(message));
    return;
  }
  throw std::runtime_error("Expected PSC rejection");
}

struct Registers {
  lead_a1::PscInstance instance;
  std::uint32_t base;
  std::uint32_t status;
  std::uint32_t control;
};

void module_transitions(Registers registers) {
  constexpr std::uint32_t ptcmd = 0x120;
  constexpr std::uint32_t ptstat = 0x128;
  constexpr std::uint64_t reset_status = 0xb00;
  constexpr std::uint64_t enabled_status = 0x1f03;
  constexpr std::uint64_t disabled_status = 0xf02;
  constexpr std::uint64_t sync_reset_status = 0x1b01;
  const lead_a1::MemoryAccess command{.address = registers.base + ptcmd, .size = 4};
  const lead_a1::MemoryAccess busy{.address = registers.base + ptstat, .size = 4};
  const lead_a1::MemoryAccess status{.address = registers.status, .size = 4};
  const lead_a1::MemoryAccess control{.address = registers.control, .size = 4};
  lead_a1::Psc psc(registers.instance);
  lead_a1::Memory memory;
  memory.map_device({.address = registers.base, .size = 0x1000, .name = "PSC", .executable = false},
                    psc);
  require(memory.read(status) == reset_status && memory.read(control) == 0 &&
          memory.read(busy) == 0 && psc.spi_state() == ModuleState::reset_disabled);
  memory.begin_instruction();
  memory.write(control, 3);
  memory.write(command, 1);
  require(memory.read(busy) == 1 && !psc.transitioning());
  rejected([&] { psc.complete_transition(); }, "committed, active transition");
  memory.abort_instruction();
  require(memory.read(status) == reset_status && memory.read(control) == 0);

  memory.write(control, 3);
  require(memory.read(status) == reset_status && memory.read(control) == 3);
  memory.write(command, 0);
  require(memory.read(busy) == 0);
  memory.write(command, 1);
  require(psc.transitioning() && memory.read(busy) == 1 && memory.read(busy) == 1);
  require(psc.spi_state() == ModuleState::reset_disabled);
  rejected([&] { memory.write(command, 1); }, "overlapping PSC PTCMD");
  rejected([&] { memory.write(control, 0); }, "overlapping PSC MDCTL");
  rejected([&] { static_cast<void>(memory.read(status)); }, "transition MDSTAT code");
  psc.complete_transition();
  require(memory.read(status) == enabled_status && memory.read(busy) == 0);
  memory.write(command, 1);
  require(!psc.transitioning());

  memory.write(control, 2);
  memory.write(command, 1);
  psc.complete_transition();
  require(psc.spi_state() == ModuleState::disabled && memory.read(status) == disabled_status);
  memory.write(control, 1);
  memory.write(command, 1);
  psc.complete_transition();
  require(psc.spi_state() == ModuleState::sync_reset && memory.read(status) == sync_reset_status);

  rejected([&] { memory.write(command, 2); }, "Unsupported or overlapping PSC PTCMD");
  rejected([&] { memory.write(control, 4); }, "Unsupported or overlapping PSC MDCTL");
  rejected([&] { memory.write(status, 0); }, "Unsupported PSC register write");
  rejected([&] { static_cast<void>(memory.read(command)); }, "Unqualified PSC PTCMD readback");
  rejected([&] { memory.write({.address = control.address, .size = 2}, 0); },
           "Unsupported PSC register write");
}

void explicit_idle_readback() {
  constexpr lead_a1::MemoryAccess ptcmd{.address = 0x120, .size = 4};
  constexpr lead_a1::MemoryAccess spi0_mdctl{.address = 0xa10, .size = 4};
  lead_a1::Psc controller(lead_a1::PscInstance::psc0, 0);
  require(controller.read(ptcmd) == 0);
  controller.write(spi0_mdctl, 3);
  controller.write(ptcmd, 1);
  rejected([&] { static_cast<void>(controller.read(ptcmd)); }, "Unqualified PSC PTCMD readback");
  controller.complete_transition();
  require(controller.read(ptcmd) == 0);
}

void shared_pru_and_spi_transition() {
  constexpr lead_a1::MemoryAccess command{.address = 0x120, .size = 4};
  constexpr lead_a1::MemoryAccess busy{.address = 0x128, .size = 4};
  constexpr lead_a1::MemoryAccess spi_status{.address = 0x810, .size = 4};
  constexpr lead_a1::MemoryAccess spi_control{.address = 0xa10, .size = 4};
  constexpr lead_a1::MemoryAccess pru_status{.address = 0x834, .size = 4};
  constexpr lead_a1::MemoryAccess pru_control{.address = 0xa34, .size = 4};
  constexpr std::uint32_t enabled = 3;
  constexpr std::uint64_t enabled_status = 0x1f03;
  constexpr std::uint64_t reset_status = 0xb00;
  constexpr std::uint64_t sync_reset_status = 0x1b01;
  lead_a1::Psc psc(lead_a1::PscInstance::psc0, {}, {.spi = ModuleState::enabled});
  require(psc.read(spi_status) == enabled_status && psc.read(pru_status) == reset_status);
  psc.write(pru_control, enabled);
  psc.write(command, 1);
  require(psc.transitioning() && psc.read(busy) == 1 && psc.read(spi_status) == enabled_status &&
          psc.pru_state() == ModuleState::reset_disabled);
  rejected([&] { static_cast<void>(psc.read(pru_status)); }, "transition MDSTAT code");
  psc.complete_transition();
  require(psc.pru_state() == ModuleState::enabled && psc.read(pru_status) == enabled_status);

  psc.begin_instruction();
  psc.write(spi_control, 0);
  psc.write(pru_control, 1);
  psc.write(command, 1);
  require(!psc.transitioning() && psc.read(busy) == 1);
  psc.commit_instruction();
  require(psc.pru_state() == ModuleState::enabled && psc.spi_state() == ModuleState::enabled);
  psc.complete_transition();
  require(psc.read(busy) == 0 && psc.read(spi_status) == reset_status &&
          psc.read(pru_status) == sync_reset_status && psc.pru_state() == ModuleState::sync_reset);
  lead_a1::Psc psc1(lead_a1::PscInstance::psc1);
  require(!psc1.pru_state());
  rejected([&] { static_cast<void>(psc1.read(pru_status)); }, "Unsupported PSC register read");
}

void spi_power_transitions() {
  lead_a1::Spi spi({.chip_selects = 3, .previous_hold = false});
  constexpr lead_a1::MemoryAccess gcr0{.address = 0, .size = 4};
  spi.set_module_power({.clock_enabled = false, .reset_asserted = true});
  require(!spi.next_event() && spi.pins() == lead_a1::SpiPins{});
  rejected([&] { spi.write(gcr0, 1); }, "PSC clock or reset blocks");
  spi.set_module_power({.clock_enabled = true, .reset_asserted = false});
  spi.write(gcr0, 1);
  spi.set_module_power({.clock_enabled = false, .reset_asserted = false});
  rejected([&] { static_cast<void>(spi.read(gcr0)); }, "PSC clock or reset blocks");
  require(spi.state().released && !spi.next_event());
  spi.set_module_power({.clock_enabled = true, .reset_asserted = false});
  require(spi.state().released && spi.read(gcr0) == 1);
  spi.set_module_power({.clock_enabled = true, .reset_asserted = true});
  require(!spi.state().released && spi.pins() == lead_a1::SpiPins{});
  spi.set_module_power({.clock_enabled = true, .reset_asserted = false});
  require(spi.read(gcr0) == 0);
}

}

int main() try {
  constexpr std::array controllers{Registers{.instance = lead_a1::PscInstance::psc0,
                                             .base = 0x01c10000,
                                             .status = 0x01c10810,
                                             .control = 0x01c10a10},
                                   Registers{.instance = lead_a1::PscInstance::psc1,
                                             .base = 0x01e27000,
                                             .status = 0x01e27828,
                                             .control = 0x01e27a28}};
  for (const auto &controller : controllers) { module_transitions(controller); }
  shared_pru_and_spi_transition();
  spi_power_transitions();
  explicit_idle_readback();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
