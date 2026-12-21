// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_worker.hpp"

#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
#include <os/os_sync_wait_on_address.h>
#endif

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
  if ((previous & waiting) == 0) { return; }
#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
  if (__builtin_available(macOS 14.4, *)) {
    static_cast<void>(
        os_sync_wake_by_address_any(&state_, sizeof(state_), OS_SYNC_WAKE_BY_ADDRESS_NONE));
    return;
  }
#endif
  state_.notify_one();
}

std::uint32_t SharcWorker::await_change(std::uint32_t current) noexcept {
  auto observed = state_.load(std::memory_order_acquire);
  if (observed != current) { return observed & ~waiting; }
  const auto parked = current | waiting;
  if (state_.compare_exchange_strong(observed, parked, std::memory_order_relaxed)) {
#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
    if (__builtin_available(macOS 14.4, *)) {
      static_assert(decltype(state_)::is_always_lock_free && sizeof(state_) == sizeof(parked));
      // Park directly on the ownership word. A wake can race registration
      // or be interrupted, so only the acquire load transfers ownership.
      while ((observed = state_.load(std::memory_order_acquire)) == parked) {
        static_cast<void>(
            os_sync_wait_on_address(&state_, parked, sizeof(state_), OS_SYNC_WAIT_ON_ADDRESS_NONE));
      }
      return observed & ~waiting;
    }
#endif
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
