// SPDX-License-Identifier: GPL-3.0-only
#pragma once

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

private:
  // Use an independent futex key for each owner on Linux.
  enum class State : std::uint32_t { idle, published, retired, stopping };

  void execute();
  void wait_for_retirement() const noexcept;

  std::atomic<State> state_{State::idle};
  Work work_{};
  std::exception_ptr fault_;
  std::jthread thread_;
};

}
