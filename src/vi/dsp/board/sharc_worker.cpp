// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_worker.hpp"

#include <atomic>
#include <exception>
#include <stdexcept>
#include <utility>

namespace lead_a1 {

SharcWorker::SharcWorker() : thread_([this] { execute(); }) {}

SharcWorker::~SharcWorker() {
  wait_for_retirement();
  state_.store(stopping, std::memory_order_release);
  state_.notify_one();
}

void SharcWorker::submit(Work work) {
  if (work.execute == nullptr || state_.load(std::memory_order_acquire) != idle) {
    throw std::logic_error("SHARC worker requires valid work and an empty slot");
  }
  work_ = work;
  state_.store(published, std::memory_order_release);
  state_.notify_one();
}

void SharcWorker::wait_for_retirement() const noexcept {
  while (state_.load(std::memory_order_acquire) == published) {
    state_.wait(published, std::memory_order_acquire);
  }
}

void SharcWorker::complete() {
  wait_for_retirement();
  if (state_.load(std::memory_order_acquire) != retired) {
    throw std::logic_error("SHARC worker has no retired work to collect");
  }
  const auto fault = std::exchange(fault_, {});
  state_.store(idle, std::memory_order_release);
  if (fault) { std::rethrow_exception(fault); }
}

void SharcWorker::execute() {
  for (;;) {
    const auto state = state_.load(std::memory_order_acquire);
    if (state == stopping) { return; }
    if (state != published) {
      state_.wait(state, std::memory_order_acquire);
      continue;
    }
    try {
      work_.execute(work_.context);
    } catch (...) { fault_ = std::current_exception(); }
    state_.store(retired, std::memory_order_release);
    state_.notify_one();
  }
}

}
