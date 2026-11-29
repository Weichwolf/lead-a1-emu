// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/timer64p.hpp"
#include "common/memory.hpp"

#include <exception>
#include <iostream>
#include <source_location>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

constexpr lead_a1::MemoryAccess tim12{.address = 0x10, .size = 4};
constexpr lead_a1::MemoryAccess tim34{.address = 0x14, .size = 4};
constexpr lead_a1::MemoryAccess prd12{.address = 0x18, .size = 4};
constexpr lead_a1::MemoryAccess prd34{.address = 0x1c, .size = 4};
constexpr lead_a1::MemoryAccess tcr{.address = 0x20, .size = 4};
constexpr lead_a1::MemoryAccess tgcr{.address = 0x24, .size = 4};
constexpr lead_a1::MemoryAccess wdtcr{.address = 0x28, .size = 4};
constexpr unsigned int continuous12 = 0x80;
constexpr unsigned int continuous34 = 0x800000;
constexpr unsigned int unchained = 4;
constexpr unsigned int release_both = 3;

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("Timer64P expectation at line " + std::to_string(where.line()));
  }
}

template <typename Action> void rejects(const Action &action, std::string_view diagnostic) {
  try {
    action();
  } catch (const std::runtime_error &error) {
    require(std::string_view(error.what()).contains(diagnostic));
    return;
  }
  throw std::runtime_error("Timer64P accepted an unsupported access");
}

void unchained_edges() {
  constexpr unsigned int initial_divider = 0x1200;
  constexpr unsigned int divider_matched = 0x2207;
  constexpr unsigned int divider_wrapped = 0x207;
  lead_a1::Timer64p timer;
  require(timer.read(tcr) == 0 && timer.read(tgcr) == 0 && timer.read(prd12) == 0 &&
          timer.read(prd34) == 0);
  // SPRUH93D Figure 26-7. The divider starts at 1 and resets after matching 2.
  timer.write(tgcr, initial_divider | unchained | release_both);
  timer.write(tim34, 15);
  timer.write(prd34, 16);
  timer.write(prd12, 3);
  timer.write(tcr, continuous12 | continuous34);
  auto event = timer.clock();
  require(!event.timer12 && !event.timer34);
  require(timer.read(tim12) == 1 && timer.read(tim34) == 15 && timer.read(tgcr) == divider_matched);
  event = timer.clock();
  require(!event.timer12 && event.timer34);
  require(timer.read(tim12) == 2 && timer.read(tim34) == 16 && timer.read(tgcr) == divider_wrapped);
  event = timer.clock();
  require(event.timer12 && !event.timer34 && timer.read(tim12) == 3 && timer.read(tim34) == 16);
  require(timer.read(tcr) == (continuous12 | continuous34 | 1));
  timer.write(tcr, timer.read(tcr));
  event = timer.clock();
  require(!event.timer12 && !event.timer34 && timer.read(tim12) == 0 && timer.read(tim34) == 16);
  require(timer.read(tcr) == (continuous12 | continuous34));
  event = timer.clock();
  require(!event.timer12 && !event.timer34 && timer.read(tim12) == 1 && timer.read(tim34) == 0);
}

void stop_and_transactions() {
  lead_a1::Timer64p timer;
  rejects([&] { timer.write(tcr, continuous12); }, "unchained mode");
  rejects([&] { timer.write(tgcr, 0xc); }, "global control");
  rejects([&] { timer.write(tcr, 0x100); }, "control bits");
  rejects([&] { timer.write(tcr, 0x40); }, "enable mode");
  rejects([&] { timer.write({.address = tgcr.address, .size = 1}, 4); }, "write width");
  rejects([&] { static_cast<void>(timer.read(wdtcr)); }, "register read");
  timer.begin_instruction();
  timer.write(tgcr, unchained | release_both);
  timer.write(tcr, continuous34);
  require(timer.read(tcr) == continuous34);
  timer.abort_instruction();
  require(timer.read(tcr) == 0 && timer.read(tgcr) == 0);

  timer.begin_instruction();
  timer.write(tgcr, unchained | release_both);
  timer.write(prd34, 4);
  timer.write(tcr, continuous34);
  timer.commit_instruction();
  require(!timer.clock().timer34 && timer.read(tim34) == 1 && timer.read(tim12) == 0);
  timer.write(tgcr, unchained | 1U);
  require(!timer.clock().timer34 && timer.read(tim34) == 1);
  timer.write(tgcr, unchained | release_both);
  require(!timer.clock().timer34 && timer.read(tim34) == 2);
  timer.write(tcr, continuous12);
  const auto stopped = timer.clock();
  require(!stopped.timer12 && !stopped.timer34 && timer.read(tim34) == 2 && timer.read(tim12) == 0);
}

}

int main() try {
  unchained_edges();
  stop_and_transactions();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
