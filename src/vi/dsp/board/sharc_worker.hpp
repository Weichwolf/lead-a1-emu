// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/board/sharc_wait.hpp"

#include <atomic>
#include <cstdint>
#include <exception>
#include <thread>

namespace lead_a1 {

// One submitter and one SHARC execution thread. Inputs stay owned by the
// submitter until completion. Completion publishes the result and all changes
// made while the worker owned the processor and its local devices.
class SharcWorker final {
public:
  struct Work {
    void *context;
    void (*execute)(void *context);
  };

  SharcWorker();
  ~SharcWorker();
  SharcWorker(const SharcWorker &) = delete;
  SharcWorker &operator=(const SharcWorker &) = delete;

  void submit(Work work);
  void complete();

  struct Waits {
    SharcWait collection;
    SharcWait peer;
    SharcWait idle;
  };

  // Submitter observations include only collected work.
  void measure_waits() noexcept;
  [[nodiscard]] Waits waits() const noexcept;

  // Accessed by the worker only during a published job.
  [[nodiscard]] SharcWait *peer_wait() noexcept { return timed_job_ ? &job_peer_ : nullptr; }

private:
  static constexpr std::uint32_t retired = 0;
  static constexpr std::uint32_t published = 1;
  static constexpr std::uint32_t stopping = 2;
  static constexpr std::uint32_t waiting = 4;

  void execute();
  void publish(std::uint32_t state) noexcept;
  [[nodiscard]] std::uint32_t await_change(std::uint32_t current) noexcept;
  bool submitted_{};

  // Use an independent futex key for each owner on Linux.
  std::atomic<std::uint32_t> state_{retired};
  Work work_{};
  std::exception_ptr fault_;
  bool measuring_{};
  Waits waits_{};
  SharcWait::Clock::time_point idle_since_;
  // Job publication transfers these fields with the work descriptor.
  bool timed_job_{};
  SharcWait job_peer_{};
  SharcWait::Clock::time_point retired_at_;
  std::jthread thread_;
};

}
