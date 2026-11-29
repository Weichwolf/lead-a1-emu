// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/pll_reset_status.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {

void require(bool condition) {
  if (!condition) { throw std::runtime_error("Independent PLLC RSTYPE expectation failed"); }
}

template <typename Action> void rejected(Action action, std::string_view message) {
  try {
    action();
  } catch (const std::exception &error) {
    require(std::string_view(error.what()).contains(message));
    return;
  }
  throw std::runtime_error("Expected PLLC RSTYPE rejection");
}

void reset_causes() {
  constexpr std::uint32_t pll = 0x01c11000;
  constexpr lead_a1::MemoryAccess rstype{.address = 0x01c110e4, .size = 4};
  lead_a1::PllResetStatus status;
  lead_a1::Memory memory;
  memory.map_device({.address = pll, .size = 0x1000, .name = "PLLC", .executable = false}, status);
  rejected([&] { static_cast<void>(memory.read(rstype)); }, "Unknown PLLC RSTYPE reset cause");

  using Cause = lead_a1::PllResetCause;
  constexpr std::array causes{Cause::power_on, Cause::external_warm, Cause::pll_software};
  constexpr std::array<std::uint64_t, 3> values{1, 2, 4};
  for (unsigned int i = 0; i < causes.size(); ++i) {
    status.latch(causes[i]);
    require(memory.read(rstype) == values[i]);
    memory.begin_instruction();
    require(memory.read(rstype) == values[i]);
    rejected([&] { status.latch(Cause::power_on); }, "active instruction");
    rejected([&] { memory.write(rstype, 0); }, "read-only");
    memory.abort_instruction();
    require(memory.read(rstype) == values[i]);
  }
  constexpr auto invalid = static_cast<Cause>(0);
  rejected([&] { status.latch(invalid); }, "Invalid PLLC reset cause");
  rejected([&] { static_cast<void>(memory.read({.address = rstype.address, .size = 2})); },
           "Unsupported PLLC register read");
  rejected([&] { memory.write({.address = pll, .size = 4}, 0); },
           "Unsupported PLLC register write");
  require(memory.read(rstype) == values.back());
}

}

int main() try {
  reset_causes();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
