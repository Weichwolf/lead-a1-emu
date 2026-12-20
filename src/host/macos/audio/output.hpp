// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "host/macos/audio/pcm_buffer.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>

namespace lead_a1 {

class CoreAudioOutput {
public:
  explicit CoreAudioOutput(std::uint32_t sample_rate);
  ~CoreAudioOutput();
  CoreAudioOutput(const CoreAudioOutput &) = delete;
  CoreAudioOutput &operator=(const CoreAudioOutput &) = delete;

  [[nodiscard]] bool send(const CoreAudioFrame &frame) noexcept;
  [[nodiscard]] std::size_t underrun_frames() const noexcept;
  void service();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}
