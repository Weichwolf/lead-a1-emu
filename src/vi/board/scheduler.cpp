// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/scheduler.hpp"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <ranges>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

std::optional<BoardEvent> earliest(const BoardScheduleState &state) {
  std::optional<BoardEvent> result;
  for (unsigned int index = 0; index < state.sources.size(); ++index) {
    const auto &source = state.sources[index];
    if (!source.next) { continue; }
    if (result) {
      const auto &previous = state.sources[result->source];
      if (*source.next > result->timestamp ||
          (*source.next == result->timestamp && source.priority >= previous.priority)) {
        continue;
      }
    }
    result = BoardEvent{.timestamp = *source.next, .source = index, .sequence = source.sequence};
  }
  return result;
}

auto insertion_point(std::ranges::subrange<std::vector<BoardEvent>::iterator> schedule,
                     const BoardScheduleState &state,
                     BoardEvent event) {
  const auto priority = state.sources[event.source].priority;
  const auto ordered = [&](BoardEvent previous) {
    if (previous.timestamp != event.timestamp) { return previous.timestamp < event.timestamp; }
    const auto earlier_priority = state.sources[previous.source].priority;
    if (earlier_priority != priority) { return earlier_priority < priority; }
    return previous.source < event.source;
  };
  return std::ranges::partition_point(schedule, ordered);
}

}

BoardScheduler::BoardScheduler(BoardScheduleState initial) : state_(std::move(initial)) {
  validate();
  scheduled_.reserve(state_.sources.size());
  for (unsigned int source = 0; source < state_.sources.size(); ++source) {
    if (const auto timestamp = state_.sources[source].next) { enqueue(source, *timestamp); }
  }
}

void BoardScheduler::enqueue(unsigned int source, std::uint64_t timestamp) {
  const BoardEvent event{
      .timestamp = timestamp, .source = source, .sequence = state_.sources[source].sequence};
  const auto position = insertion_point(std::ranges::subrange(scheduled_), state_, event);
  scheduled_.insert(position, event);
}

void BoardScheduler::validate() const {
  if (state_.sources.empty() || state_.sources.size() > std::numeric_limits<unsigned int>::max()) {
    throw std::invalid_argument("Board scheduler requires explicit bounded sources");
  }
  for (const auto &source : state_.sources) {
    if (source.next && *source.next < state_.frontier) {
      throw std::invalid_argument("Board source precedes the causal frontier");
    }
  }
  if (state_.active && (state_.active->event != earliest(state_) ||
                        state_.active->event.timestamp != state_.frontier)) {
    throw std::invalid_argument("Invalid active board dispatch snapshot");
  }
}

std::optional<BoardEvent> BoardScheduler::next() const {
  if (state_.active) { return state_.active->event; }
  if (scheduled_.empty()) { return {}; }
  return scheduled_.front();
}

std::optional<BoardEvent> BoardScheduler::second() const {
  if (scheduled_.size() < 2) { return {}; }
  return scheduled_[1];
}

std::optional<BoardDispatch> BoardScheduler::claim() {
  if (state_.active) { return state_.active; }
  const auto event = next();
  if (!event) { return {}; }
  state_.frontier = event->timestamp;
  state_.active = BoardDispatch{.event = *event};
  return state_.active;
}

BoardDispatch &BoardScheduler::checked_active(BoardEvent event) {
  if (!state_.active || state_.active->event != event) {
    throw std::logic_error("Board operation requires its exact active event/sequence");
  }
  return *state_.active;
}

std::uint64_t BoardScheduler::grant_cycles(BoardEvent event, std::uint64_t frontier) const {
  if (!state_.active || state_.active->event != event || state_.active->retired ||
      frontier < event.timestamp) {
    throw std::logic_error("Board grant requires the active event at a published frontier");
  }
  auto cycles = frontier - event.timestamp;
  if (scheduled_.size() > 1) {
    cycles = std::min(cycles, scheduled_[1].timestamp - event.timestamp);
  }
  return std::max(std::uint64_t{1}, cycles);
}

void BoardScheduler::advance_idle_sources(std::uint64_t before,
                                          std::span<const BoardIdleAdvance> advances) {
  if (state_.active || before < state_.frontier) {
    throw std::logic_error("Idle advance requires an unclaimed future board boundary");
  }
  const auto before_cut = [before](BoardEvent event) { return event.timestamp < before; };
  const auto end = std::ranges::partition_point(scheduled_, before_cut);
  const auto due = std::span(scheduled_.begin(), end);
  if (advances.size() != due.size()) {
    throw std::invalid_argument("Idle advance must cover every source due before the boundary");
  }
  for (const auto &advance : advances) {
    const auto first = std::ranges::find(due, advance.source, &BoardEvent::source);
    if (first == due.end() || advance.events == 0 || advance.last < first->timestamp ||
        advance.last >= before || advance.next < before ||
        advance.events - 1 > advance.last - first->timestamp ||
        (advance.events == 1 && advance.last != first->timestamp) ||
        advance.events > std::numeric_limits<std::uint64_t>::max() - first->sequence ||
        std::ranges::count(advances, advance.source, &BoardIdleAdvance::source) != 1) {
      throw std::invalid_argument("Invalid idle board source advance");
    }
  }
  scheduled_.erase(scheduled_.begin(), end);
  for (const auto &advance : advances) {
    auto &source = state_.sources[advance.source];
    source.sequence += advance.events;
    source.next = advance.next;
    state_.frontier = std::max(state_.frontier, advance.last);
    enqueue(advance.source, advance.next);
  }
}

void BoardScheduler::retire(BoardEvent event) {
  auto &dispatch = checked_active(event);
  if (dispatch.retired) { throw std::logic_error("Board guest action already retired"); }
  dispatch.retired = true;
}

void BoardScheduler::complete(BoardEvent event, std::optional<std::uint64_t> next) {
  const auto &dispatch = checked_active(event);
  if (!dispatch.retired) { throw std::logic_error("Board guest action has not retired"); }
  auto &source = state_.sources[event.source];
  if ((next && *next <= event.timestamp) ||
      source.sequence == std::numeric_limits<std::uint64_t>::max()) {
    throw std::invalid_argument(
        "Board completion needs a future timestamp and unexhausted sequence");
  }
  source.next = next;
  ++source.sequence;
  const auto head = scheduled_.begin();
  if (next) {
    const BoardEvent replacement{
        .timestamp = *next, .source = event.source, .sequence = source.sequence};
    const auto following = std::next(head);
    const auto position =
        insertion_point(std::ranges::subrange(following, scheduled_.end()), state_, replacement);
    std::ranges::move(std::ranges::subrange(following, position), head);
    *std::prev(position) = replacement;
  } else {
    scheduled_.erase(head);
  }
  state_.active.reset();
}

void BoardScheduler::rearm(unsigned int source, std::uint64_t timestamp) {
  if (state_.active || source >= state_.sources.size() || state_.sources[source].next ||
      timestamp < state_.frontier) {
    throw std::invalid_argument("Board rearm requires an idle parked source and nonpast timestamp");
  }
  enqueue(source, timestamp);
  state_.sources[source].next = timestamp;
}

void BoardScheduler::park(unsigned int source) {
  if (state_.active || source >= state_.sources.size()) {
    throw std::invalid_argument("Board park requires a valid source and idle scheduler");
  }
  const auto entry = std::ranges::find(scheduled_, source, &BoardEvent::source);
  if (entry != scheduled_.end()) { scheduled_.erase(entry); }
  state_.sources[source].next.reset();
}

}
