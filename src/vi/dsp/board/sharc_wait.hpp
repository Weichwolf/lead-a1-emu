// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
#include <os/os_sync_wait_on_address.h>
#endif

#include <atomic>
#include <chrono>
#include <cstdint>

namespace lead_a1 {

struct SharcWait {
  using Clock = std::chrono::steady_clock;
  std::uint64_t count{};
  std::chrono::nanoseconds elapsed{};

  static void wake(std::atomic<std::uint32_t> &word) noexcept {
#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
    if (__builtin_available(macOS 14.4, *)) {
      static_cast<void>(
          os_sync_wake_by_address_any(&word, sizeof(word), OS_SYNC_WAKE_BY_ADDRESS_NONE));
      return;
    }
#endif
    word.notify_one();
  }

  static void park(std::atomic<std::uint32_t> &word, std::uint32_t parked) noexcept {
#if defined(__APPLE__) && __has_include(<os/os_sync_wait_on_address.h>)
    if (__builtin_available(macOS 14.4, *)) {
      static_assert(std::atomic<std::uint32_t>::is_always_lock_free &&
                    sizeof(word) == sizeof(parked));
      // Park directly on the ownership word. A wake can race registration
      // or be interrupted, so only the acquire load transfers ownership.
      while (word.load(std::memory_order_acquire) == parked) {
        static_cast<void>(
            os_sync_wait_on_address(&word, parked, sizeof(word), OS_SYNC_WAIT_ON_ADDRESS_NONE));
      }
      return;
    }
#endif
    word.wait(parked, std::memory_order_acquire);
  }

  void record(Clock::time_point start) noexcept {
    ++count;
    elapsed += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start);
  }
};

}
