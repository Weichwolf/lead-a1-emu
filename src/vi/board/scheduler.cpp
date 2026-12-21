// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/scheduler.hpp"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <ranges>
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

std::uint64_t BoardScheduler::active_through(std::uint64_t horizon) const {
  if (!state_.active || state_.active->retired || horizon < state_.frontier) {
    throw std::logic_error("An owner interval needs a live claim within the horizon");
  }
  if (scheduled_.size() == 1) { return horizon; }
  const auto next = scheduled_[1].timestamp;
  // At a tie only this owner's current issue is admitted.
  return next == state_.frontier ? next : std::min(horizon, next - 1);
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

void BoardScheduler::complete_independent(BoardEvent event, std::optional<std::uint64_t> next) {
  if (state_.active || event.source >= state_.sources.size()) {
    throw std::invalid_argument(
        "Independent publication requires an idle calendar and valid source");
  }
  auto &source = state_.sources[event.source];
  if (source.next != event.timestamp || source.sequence != event.sequence ||
      (next && *next <= event.timestamp) ||
      source.sequence == std::numeric_limits<std::uint64_t>::max()) {
    throw std::invalid_argument("Invalid independent publication ticket or deadline");
  }
  park(event.source);
  ++source.sequence;
  if (next) { rearm(event.source, *next); }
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
