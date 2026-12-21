// SPDX-License-Identifier: GPL-3.0-only
#pragma once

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
    lane.progress.store(index + 1, std::memory_order_release);
    lane.progress.notify_one();
  }

  void close(unsigned sender) noexcept {
    auto &progress = lanes_[sender].progress;
    progress.fetch_or(closed, std::memory_order_release);
    progress.notify_one();
  }

  struct Request {
    unsigned receiver;
    unsigned index;
  };

  [[nodiscard]] std::optional<SharcTdmWords> receive(Request request) const {
    const auto [receiver, index] = request;
    const auto &lane = lanes_.at(1U - receiver);
    for (;;) {
      const auto progress = lane.progress.load(std::memory_order_acquire);
      if ((progress & ~closed) > index) { return lane.words.at(index); }
      if ((progress & closed) != 0) { return {}; }
      lane.progress.wait(progress, std::memory_order_acquire);
    }
  }

private:
  static constexpr unsigned closed = 1U << 31;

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
