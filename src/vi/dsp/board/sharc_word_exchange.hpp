// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/board/sharc_wait.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// One writer and one reader per direction. A word stays immutable until
// both owners retire. Closing a direction preserves its published prefix.
class SharcWordExchange {
public:
  static constexpr unsigned slots = 12;

  struct Step {
    std::uint32_t launch;
    std::uint32_t complete;
    std::uint32_t host;
    std::optional<std::uint32_t> next_launch{std::nullopt};
  };

  void reset() noexcept {
    count_ = 0;
    limit_ = 0;
    for (auto &lane : lanes_) { lane.progress.store(0, std::memory_order_relaxed); }
  }

  void append(Step step, std::uint32_t end) {
    steps_.at(count_) = step;
    ++count_;
    limit_ = end;
  }

  [[nodiscard]] unsigned size() const noexcept { return count_; }

  [[nodiscard]] std::uint32_t limit() const noexcept { return limit_; }

  [[nodiscard]] const Step &step(unsigned index) const { return steps_.at(index); }

  void send(unsigned sender, const SharcTdmWords &words, unsigned index) {
    auto &lane = lanes_.at(sender);
    lane.words.at(index) = words;
    const auto previous = lane.progress.exchange(index + 1, std::memory_order_release);
    if ((previous & waiting) != 0) { lane.progress.notify_one(); }
  }

  void close(unsigned sender) noexcept {
    auto &progress = lanes_[sender].progress;
    const auto previous = progress.fetch_or(closed, std::memory_order_release);
    if ((previous & waiting) != 0) { progress.notify_one(); }
  }

  struct Request {
    unsigned receiver;
    unsigned index;
  };

  [[nodiscard]] std::optional<SharcTdmWords> receive(Request request, SharcWait *wait = nullptr) {
    const auto [receiver, index] = request;
    auto &lane = lanes_.at(1U - receiver);
    for (;;) {
      auto progress = lane.progress.load(std::memory_order_acquire);
      if ((progress & ~(closed | waiting)) > index) { return lane.words.at(index); }
      if ((progress & closed) != 0) { return {}; }
      // One receiver per lane. Register against the observed prefix so a
      // concurrent send or close either prevents sleep or wakes this reader.
      const auto parked = progress | waiting;
      if (lane.progress.compare_exchange_strong(progress, parked, std::memory_order_relaxed)) {
        const auto start =
            wait != nullptr ? SharcWait::Clock::now() : SharcWait::Clock::time_point{};
        lane.progress.wait(parked, std::memory_order_acquire);
        if (wait != nullptr) { wait->record(start); }
      }
    }
  }

private:
  static constexpr unsigned closed = 1U << 31;

  static constexpr unsigned waiting = 1U << 30;

  struct Lane {
    std::atomic<unsigned> progress;
    std::array<SharcTdmWords, slots> words{};
  };

  std::array<Lane, 2> lanes_{};
  std::array<Step, slots> steps_{};
  unsigned count_{};
  std::uint32_t limit_{};
};

}
