// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "host/audio/spsc_ring.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <span>

namespace lead_a1 {

using CoreAudioFrame = std::array<float, 2>;

class CoreAudioPcmBuffer {
public:
  explicit CoreAudioPcmBuffer(std::size_t capacity) : frames_(capacity) {}

  [[nodiscard]] bool send(const CoreAudioFrame &frame) noexcept {
    return frames_.send(std::span(&frame, 1)) == 1;
  }

  [[nodiscard]] std::size_t queued() const noexcept { return frames_.read_space(); }

  [[nodiscard]] std::size_t underrun_frames() const noexcept {
    return underruns_.load(std::memory_order_relaxed);
  }

  // The host callback alone consumes interleaved stereo frames.
  [[nodiscard]] std::size_t render(std::span<float> output) noexcept {
    std::size_t supplied{};
    for (std::size_t offset = 0; offset < output.size(); offset += 2) {
      CoreAudioFrame frame{};
      if (frames_.receive(frame)) { ++supplied; }
      output[offset] = frame[0];
      output[offset + 1] = frame[1];
    }
    const auto missing = (output.size() / 2) - supplied;
    if (missing != 0) { underruns_.fetch_add(missing, std::memory_order_relaxed); }
    return supplied;
  }

private:
  static_assert(std::atomic<std::size_t>::is_always_lock_free);
  SpscRing<CoreAudioFrame> frames_;
  std::atomic<std::size_t> underruns_;
};

}
