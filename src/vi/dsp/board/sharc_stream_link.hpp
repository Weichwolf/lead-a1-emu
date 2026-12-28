// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/board/sharc_wait.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// Local CCLK indices relative to the first unsettled link clock. A transmit
// and the receive at the other end are two events in the same numbered slot.
struct SharcStreamSlot {
  using Clock = std::uint64_t;
  static constexpr unsigned word = SharcTdmClockPhase::clocks_per_word;
  static constexpr unsigned slots = SharcTdmClockPhase::clocks_per_frame / word;
  static constexpr unsigned sample = SharcTdmClockPhase::clocks_per_bit / 2;

  Clock completion{};
  unsigned slot{};
  bool launched{};

  [[nodiscard]] Clock next() const { return launched ? completion : completion - (word - sample); }

  [[nodiscard]] Clock deadline(unsigned private_words) const {
    if (private_words == 0) { return next(); }
    return completion + (Clock{private_words - 1} * word) + sample;
  }

  void retire() {
    completion += word;
    if (++slot == slots) { slot = 0; }
    launched = false;
  }
};

// One writer and one reader. Both directions use the same sequence starting
// at one. To launch n+1 an owner must have consumed n from its peer, and it
// may advertise just one further immutable buffered slot. Thus publishing
// n+8 happens after the reader finished with n via the reverse direction.
// A continuous ring avoids a board barrier at every buffer or frame reset.
class alignas(128) SharcStreamLink {
public:
  using Sequence = std::uint64_t;
  static constexpr std::uint32_t mask = (1U << 30) - 1;

  void send(Sequence index, const SharcTdmWords &words) noexcept {
    words_[index % words_.size()] = words;
    const auto previous =
        progress_.exchange(static_cast<std::uint32_t>(index & mask), std::memory_order_release);
    if ((previous & waiting) != 0) { SharcWait::wake(progress_); }
  }

  [[nodiscard]] bool matches(Sequence index, const SharcTdmWords &words) const noexcept {
    return words_[index % words_.size()] == words;
  }

  // The writer closes on failure. Already advertised data remains readable.
  void close() noexcept {
    const auto previous = progress_.fetch_or(closed, std::memory_order_release);
    if ((previous & waiting) != 0) { SharcWait::wake(progress_); }
  }

  [[nodiscard]] std::optional<SharcTdmWords> receive(Sequence index, SharcWait *delay) noexcept {
    constexpr unsigned spin_limit = 96;
    unsigned spins = 0;
    for (;;) {
      auto progress = progress_.load(std::memory_order_acquire);
      const auto distance = ((progress & mask) + (mask + 1) - (index & mask)) & mask;
      if (distance < words_.size()) { return words_[index % words_.size()]; }
      if ((progress & closed) != 0) { return {}; }
      if (++spins < spin_limit) { continue; }
      const auto parked = progress | waiting;
      if (progress_.compare_exchange_strong(progress, parked, std::memory_order_relaxed)) {
        const auto start =
            delay != nullptr ? SharcWait::Clock::now() : SharcWait::Clock::time_point{};
        SharcWait::park(progress_, parked);
        if (delay != nullptr) { delay->record(start); }
      }
    }
  }

private:
  static constexpr std::uint32_t waiting = 1U << 31;
  static constexpr std::uint32_t closed = 1U << 30;
  std::atomic<std::uint32_t> progress_;
  std::array<SharcTdmWords, 8> words_{};
};
}
