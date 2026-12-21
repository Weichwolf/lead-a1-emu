// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <chrono>
#include <cstdint>

namespace lead_a1 {

struct SharcWait {
  using Clock = std::chrono::steady_clock;
  std::uint64_t count{};
  std::chrono::nanoseconds elapsed{};

  void record(Clock::time_point start) noexcept {
    ++count;
    elapsed += std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start);
  }
};

}
