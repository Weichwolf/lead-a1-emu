// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_worker.hpp"

#include <atomic>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <utility>

namespace lead_a1 {

SharcWorker::SharcWorker() : thread_([this] { execute(); }) {}

SharcWorker::~SharcWorker() {
  if (submitted_) { static_cast<void>(await_change(published)); }
  publish(stopping);
}

void SharcWorker::publish(std::uint32_t state) noexcept {
  // Registering a waiter and handing over ownership share one atomic word.
  // A concurrent publication either wins the race or wakes the registered peer.
  const auto previous = state_.exchange(state, std::memory_order_release);
  if ((previous & waiting) != 0) { state_.notify_one(); }
}

std::uint32_t SharcWorker::await_change(std::uint32_t current) noexcept {
  auto observed = state_.load(std::memory_order_acquire);
  if (observed != current) { return observed & ~waiting; }
  const auto parked = current | waiting;
  if (state_.compare_exchange_strong(observed, parked, std::memory_order_relaxed)) {
    state_.wait(parked, std::memory_order_acquire);
  }
  return state_.load(std::memory_order_acquire) & ~waiting;
}

void SharcWorker::submit(Work work) {
  if (work.execute == nullptr || submitted_) {
    throw std::logic_error("SHARC worker requires valid work and an empty slot");
  }
  work_ = work;
  submitted_ = true;
  publish(published);
}

void SharcWorker::complete() {
  if (!submitted_ || await_change(published) != retired) {
    throw std::logic_error("SHARC worker has no retired work to collect");
  }
  submitted_ = false;
  if (fault_) { std::rethrow_exception(std::exchange(fault_, {})); }
}

void SharcWorker::execute() {
  while (await_change(retired) != stopping) {
    try {
      work_.execute(work_.context);
    } catch (...) { fault_ = std::current_exception(); }
    publish(retired);
  }
}

}
