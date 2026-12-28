// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/audio_clock.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <string>

namespace {

using Event = lead_a1::BoardEvent;
constexpr auto max_time = std::numeric_limits<std::uint64_t>::max();

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("Board scheduler expectation at line " + std::to_string(where.line()));
  }
}

template <typename Value> Value present(const std::optional<Value> &value) {
  if (!value) { throw std::runtime_error("Missing scheduled board dispatch"); }
  return *value;
}

template <typename Action> void rejected(const Action &action, const std::string &reason) {
  try {
    action();
  } catch (const std::exception &error) {
    if (std::string(error.what()).find(reason) != std::string::npos) { return; }
    throw std::runtime_error("Expected " + reason + ": " + error.what());
  }
  throw std::runtime_error("Missing scheduler rejection: " + reason);
}

void literal_order_and_source_cadences() {
  lead_a1::BoardScheduler scheduler({.sources = {{.next = 0, .priority = 10},
                                                 {.next = 0, .priority = 0},
                                                 {.next = std::nullopt, .priority = 0}}});
  constexpr std::array<Event, 10> events{{{.timestamp = 0, .source = 1, .sequence = 0},
                                          {.timestamp = 0, .source = 0, .sequence = 0},
                                          {.timestamp = 3, .source = 0, .sequence = 1},
                                          {.timestamp = 5, .source = 1, .sequence = 1},
                                          {.timestamp = 6, .source = 0, .sequence = 2},
                                          {.timestamp = 9, .source = 0, .sequence = 3},
                                          {.timestamp = 10, .source = 1, .sequence = 2},
                                          {.timestamp = 12, .source = 0, .sequence = 4},
                                          {.timestamp = 15, .source = 1, .sequence = 3},
                                          {.timestamp = 15, .source = 0, .sequence = 5}}};
  constexpr std::array<std::uint64_t, 2> periods{3, 5};
  for (const auto expected : events) {
    require(scheduler.next() == expected);
    const auto dispatch = scheduler.claim();
    require(dispatch && dispatch->event == expected && !dispatch->retired &&
            scheduler.state().frontier == expected.timestamp && scheduler.claim() == dispatch);
    scheduler.retire(expected);
    scheduler.complete(expected, expected.timestamp + periods[expected.source]);
  }
  constexpr std::array<std::uint64_t, 2> following{18, 20};
  require(scheduler.state().sources[0].next == following[0] &&
          scheduler.state().sources[1].next == following[1] && !scheduler.state().sources[2].next);
}

void owner_interval() {
  lead_a1::BoardScheduler scheduler({.sources = {{.next = 0}, {.next = 0}, {.next = 9}}});
  rejected([&] { static_cast<void>(scheduler.active_through(10)); }, "live claim");
  const auto first = present(scheduler.claim()).event;
  require(scheduler.active_through(10) == 0);
  scheduler.retire(first);
  rejected([&] { static_cast<void>(scheduler.active_through(10)); }, "live claim");
  scheduler.complete(first, std::nullopt);
  const auto second = present(scheduler.claim()).event;
  require(scheduler.active_through(10) == 8 && scheduler.active_through(5) == 5);
  scheduler.retire(second);
  scheduler.complete(second, std::nullopt);
  require(present(scheduler.claim()).event.timestamp == 9);
  rejected([&] { static_cast<void>(scheduler.active_through(8)); }, "live claim");
  require(scheduler.active_through(max_time) == max_time);
}

void retained_execution_and_publication() {
  lead_a1::BoardScheduler scheduler({.sources = {{.next = 7}}});
  constexpr Event event{.timestamp = 7};
  rejected([&] { scheduler.retire(event); }, "active event/sequence");
  const auto dispatch = scheduler.claim();
  require(dispatch && dispatch->event == event && !dispatch->retired);
  const auto execution = scheduler.state();
  rejected([&] { scheduler.complete(event, 8); }, "has not retired");
  require(scheduler.state() == execution && scheduler.claim() == dispatch);
  lead_a1::BoardScheduler before(execution);
  require(before.claim() == dispatch);
  scheduler.retire(event);
  const auto publication = scheduler.state();
  require(present(publication.active).retired);
  rejected([&] { scheduler.retire(event); }, "already retired");
  rejected([&] { scheduler.complete(event, 7); }, "future timestamp");
  rejected([&] { scheduler.rearm(0, 8); }, "idle parked source");
  require(scheduler.state() == publication && present(scheduler.claim()).retired);
  lead_a1::BoardScheduler restored(publication);
  scheduler.complete(event, 8);
  restored.complete(event, 8);
  require(scheduler.state() == restored.state() && !scheduler.state().active &&
          scheduler.next() == (Event{.timestamp = 8, .sequence = 1}));
}

void park_rearm_and_stale_tickets() {
  lead_a1::BoardScheduler scheduler({.sources = {{.next = 7}, {.next = 7}}});
  constexpr Event first{.timestamp = 7};
  require(present(scheduler.claim()).event == first);
  scheduler.retire(first);
  scheduler.complete(first, {});
  require(scheduler.next() == (Event{.timestamp = 7, .source = 1}));
  rejected([&] { scheduler.rearm(0, 6); }, "nonpast timestamp");
  scheduler.rearm(0, 7);
  constexpr Event resumed{.timestamp = 7, .sequence = 1};
  require(present(scheduler.claim()).event == resumed);
  const auto saved = scheduler.state();
  rejected([&] { scheduler.retire(first); }, "active event/sequence");
  require(scheduler.state() == saved);
  scheduler.retire(resumed);
  scheduler.complete(resumed, {});
  constexpr Event second{.timestamp = 7, .source = 1};
  require(present(scheduler.claim()).event == second);
  scheduler.retire(second);
  scheduler.complete(second, {});
  require(!scheduler.next() && !scheduler.claim());
}

void independent_publication() {
  lead_a1::BoardScheduler scheduler({.sources = {{.next = 4}, {.next = 7}, {.next = 8}}});
  constexpr Event local{.timestamp = 7, .source = 1};
  rejected([&] { scheduler.complete_independent(local, 7); }, "ticket or deadline");
  scheduler.complete_independent(local, 9);
  require(scheduler.state().frontier == 0 && scheduler.pending().size() == 3);
  require(scheduler.pending()[1] == Event{.timestamp = 8, .source = 2});
  constexpr Event later{.timestamp = 9, .source = 1, .sequence = 1};
  require(scheduler.pending().back() == later);
  rejected([&] { scheduler.complete_independent(local, {}); }, "ticket or deadline");
  const auto first = present(scheduler.claim()).event;
  require(first == Event{.timestamp = 4});
  rejected([&] { scheduler.complete_independent(later, {}); }, "idle calendar");
  scheduler.retire(first);
  scheduler.complete(first, {});
  scheduler.complete_independent(later, {});
  require(scheduler.state().frontier == 4 && scheduler.pending().size() == 1);
}

void malformed_state_and_boundaries() {
  rejected([] { const lead_a1::BoardScheduler empty({}); }, "explicit bounded sources");
  lead_a1::BoardScheduleState bad{.sources = {{.next = 1}}, .frontier = 2};
  rejected([&] { const lead_a1::BoardScheduler invalid(bad); }, "causal frontier");
  bad = {.sources = {{.next = 7}, {.next = 7}},
         .frontier = 7,
         .active = lead_a1::BoardDispatch{.event = {.timestamp = 7, .source = 1}}};
  rejected([&] { const lead_a1::BoardScheduler invalid(bad); }, "active board dispatch");
  bad.active = lead_a1::BoardDispatch{.event = {.timestamp = 7, .sequence = 1}};
  rejected([&] { const lead_a1::BoardScheduler invalid(bad); }, "active board dispatch");
  lead_a1::BoardScheduler scheduler({.sources = {{}}});
  scheduler.rearm(0, max_time);
  constexpr Event last{.timestamp = max_time};
  require(present(scheduler.claim()).event == last);
  scheduler.retire(last);
  scheduler.complete(last, {});
  require(!scheduler.next() && scheduler.state().frontier == max_time);
  scheduler.rearm(0, max_time);
  constexpr Event same_time{.timestamp = max_time, .sequence = 1};
  require(present(scheduler.claim()).event == same_time);
  scheduler.retire(same_time);
  const auto saved = scheduler.state();
  rejected([&] { scheduler.complete(same_time, 0); }, "future timestamp");
  require(scheduler.state() == saved);
  lead_a1::BoardScheduler exhausted({.sources = {{.next = 0, .sequence = max_time}}});
  const auto event = present(exhausted.claim()).event;
  exhausted.retire(event);
  const auto before = exhausted.state();
  rejected([&] { exhausted.complete(event, {}); }, "unexhausted sequence");
  require(exhausted.state() == before);
}

void phase_ordering() {
  constexpr lead_a1::SharcClockRatio ratio{.numerator = 5, .denominator = 4};
  const lead_a1::DspCadence issue(ratio);
  auto effect = issue;
  require(issue == effect && issue.precedes_within_cycle(effect));
  require(effect.advance(1) == 1 && issue.precedes_within_cycle(effect) &&
          !effect.precedes_within_cycle(issue));
  require(effect.advance(1) == 1 && !issue.precedes_within_cycle(effect));
  require(effect.advance(2) == 3 && issue == effect);
  require(!issue.precedes_within_cycle(lead_a1::DspCadence({.numerator = 2})));
}

void staggered_handoff() {
  constexpr auto rate = 44'100U;
  const lead_a1::DspCadence first(lead_a1::application_clock(rate));
  auto second = first;
  const auto ticks = second.advance(1);
  require(ticks == 2 && first.issue_offset(second, ticks) == 1);
  require(first.issue_offset(first, 0) == 0);
  rejected([&] { static_cast<void>(first.issue_offset(first, ticks)); }, "issue phases");
  rejected([&] { static_cast<void>(first.issue_offset(second, ticks - 1)); }, "issue phases");
  require(first.precedes_within_cycle(first, 1));
  require(!first.precedes_within_cycle(first, 2));
  require(!first.precedes_within_cycle(first, std::numeric_limits<std::uint64_t>::max()));
  // Compare the admission proof against a complete period of actual
  // issue and DMA timestamps for every starting phase of this divider.
  constexpr lead_a1::SharcClockRatio divider{.numerator = 11, .denominator = 5};
  lead_a1::DspCadence cpu(divider);
  for (unsigned i = 0; i < divider.denominator; ++i) {
    lead_a1::DspCadence serial(divider);
    for (unsigned j = 0; j < divider.denominator; ++j) {
      for (std::uint64_t skew = 0; skew <= 3; ++skew) {
        auto issue = cpu;
        auto effect = serial;
        std::uint64_t begin = 0;
        auto at = skew;
        bool ordered = true;
        for (unsigned k = 0; k < divider.denominator; ++k) {
          const auto end = begin + issue.advance(1);
          ordered = ordered && begin <= at && at < end;
          begin = end;
          at += effect.advance(1);
        }
        require(ordered == cpu.precedes_within_cycle(serial, skew));
      }
      static_cast<void>(serial.advance(1));
    }
    static_cast<void>(cpu.advance(1));
  }
}

void cadence_budget_matches_scalar_steps() {
  constexpr auto rate_44_1_khz = 44'100U;
  constexpr auto rate_48_khz = 48'000U;
  constexpr lead_a1::SharcClockRatio ratio_44_1_khz{.numerator = 11'875, .denominator = 5'292};
  constexpr lead_a1::SharcClockRatio ratio_48_khz{.numerator = 2'375, .denominator = 1'152};
  require(lead_a1::application_clock(rate_44_1_khz) == ratio_44_1_khz);
  require(lead_a1::application_clock(rate_48_khz) == ratio_48_khz);
  constexpr std::array rates{rate_44_1_khz, rate_48_khz};
  constexpr auto largest = std::numeric_limits<std::uint64_t>::max();
  for (const auto rate : rates) {
    const auto ratio = lead_a1::application_clock(rate);
    lead_a1::DspCadence cadence(ratio);
    for (std::uint64_t phase = 0; phase < 16; ++phase) {
      for (std::uint64_t limit = 0; limit < 64; ++limit) {
        auto reference = cadence;
        std::uint64_t elapsed = 0;
        std::uint64_t count = 0;
        for (auto interval = reference.advance(1); interval <= limit - elapsed;
             interval = reference.advance(1)) {
          elapsed += interval;
          ++count;
        }
        auto granted = cadence;
        const auto admitted = cadence.cycles_fitting(limit);
        require(admitted == count && granted.advance(admitted) == elapsed);
        require(granted.advance(1) > limit - elapsed);
      }
      static_cast<void>(cadence.advance(1));
    }
    require(lead_a1::DspCadence(ratio).cycles_fitting(largest) == largest / ratio.numerator);
  }
}

}

int main() try {
  phase_ordering();
  staggered_handoff();
  literal_order_and_source_cadences();
  owner_interval();
  retained_execution_and_publication();
  park_rearm_and_stale_tickets();
  independent_publication();
  malformed_state_and_boundaries();
  cadence_budget_matches_scalar_steps();
  std::cout << "Board event order, retained publication, source rearm and snapshot guards pass\n";
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
