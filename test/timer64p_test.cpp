// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/timer64p.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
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

struct TimerCase {
  std::uint32_t period;
  std::uint32_t count;
  std::uint32_t enable;
  std::uint32_t divider;
};

void quiet_prefix(TimerCase scenario) {
  const auto [period, count, enable, divider_configuration] = scenario;
  lead_a1::Timer64p scalar;
  lead_a1::Timer64p grouped;
  for (auto *timer : {&scalar, &grouped}) {
    timer->write(tgcr, unchained | release_both | divider_configuration);
    timer->write(tim12, count);
    timer->write(tim34, count);
    timer->write(prd12, period);
    timer->write(prd34, period);
    timer->write(tcr, enable);
  }
  const auto compare_registers = [&] {
    for (const auto access : {tim12, tim34, prd12, prd34, tcr, tgcr}) {
      require(grouped.read(access) == scalar.read(access));
    }
  };
  constexpr std::uint64_t horizon = 272;
  const auto match = grouped.next_match().value_or(horizon + 1);
  if (match <= horizon) {
    require(!grouped.advance_quiet(match));
    compare_registers();
  }
  const auto clocks = std::min(horizon, match - 1);
  require(grouped.advance_quiet(clocks));
  for (std::uint64_t clock = 0; clock < clocks; ++clock) {
    const auto event = scalar.clock();
    require(!event.timer12 && !event.timer34);
  }
  compare_registers();
  if (match <= horizon) {
    require(grouped.next_match() == 1);
    const auto expected = scalar.clock();
    const auto actual = grouped.clock();
    require((actual.timer12 || actual.timer34) && actual.timer12 == expected.timer12 &&
            actual.timer34 == expected.timer34);
    compare_registers();
  }
}

void quiet_clocks() {
  constexpr auto max_count = std::numeric_limits<std::uint32_t>::max();
  constexpr unsigned int prescale_shift = 8;
  constexpr unsigned int divider_shift = 12;
  for (const auto period : {0U, 1U, 2U, 7U, 31U, 270U, max_count}) {
    for (const auto count : {0U, 1U, period, max_count}) {
      for (const auto enable : {0U, continuous12, continuous34, continuous12 | continuous34}) {
        for (const auto prescale : {0U, 1U, 7U, 15U}) {
          for (unsigned int divider = 0; divider < 16; ++divider) {
            quiet_prefix({.period = period,
                          .count = count,
                          .enable = enable,
                          .divider = (prescale << prescale_shift) | (divider << divider_shift)});
          }
        }
      }
    }
  }

  lead_a1::Timer64p wrapped;
  wrapped.write(tgcr, unchained | release_both);
  wrapped.write(tim12, 4);
  wrapped.write(prd12, 3);
  wrapped.write(tcr, continuous12);
  const auto deadline = std::uint64_t{max_count};
  require(wrapped.next_match() == deadline && wrapped.advance_quiet(deadline - 1));
  require(wrapped.read(tim12) == 2 && wrapped.clock().timer12);
  wrapped.begin_instruction();
  require(!wrapped.advance_quiet(1));
  wrapped.abort_instruction();
}

}

int main() try {
  unchained_edges();
  stop_and_transactions();
  quiet_clocks();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
