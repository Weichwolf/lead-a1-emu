// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

namespace lead_a1 {

using JackPcmFrame = std::array<float, 4>;

struct JackMidiByte {
  std::uint64_t period_start{};
  std::uint64_t frame{};
  std::uint8_t byte{};
};

struct JackStatus {
  std::uint64_t empty_output_frames{};
  std::uint64_t dropped_midi_events{};
  std::uint64_t xruns{};
  bool sample_rate_changed{};
  bool shutdown{};
};

class JackEndpoint {
public:
  explicit JackEndpoint(unsigned int sample_rate);
  ~JackEndpoint();
  JackEndpoint(const JackEndpoint &) = delete;
  JackEndpoint &operator=(const JackEndpoint &) = delete;

  // Both directions have one VM owner opposite the JACK process callback.
  [[nodiscard]] std::size_t send(std::span<const JackPcmFrame> frames) noexcept;
  [[nodiscard]] std::optional<JackMidiByte> receive() noexcept;
  [[nodiscard]] JackStatus status() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}
