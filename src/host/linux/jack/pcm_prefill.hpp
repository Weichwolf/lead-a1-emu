// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>

namespace lead_a1 {

class PcmPrefill {
public:
  explicit PcmPrefill(std::size_t target) noexcept : target_(target) {}

  [[nodiscard]] std::size_t target() const noexcept { return target_; }

  [[nodiscard]] bool ready(std::size_t queued) noexcept {
    started_ = started_ || queued >= target_;
    return started_;
  }

private:
  const std::size_t target_;
  bool started_{};
};

}
