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

struct JackPcmReserve {
  std::int64_t frames{};
  std::uint64_t period_start{};
};

struct JackPcmStatus {
  std::uint64_t active_periods{};
  std::uint64_t underfilled_periods{};
  std::optional<JackPcmReserve> minimum_reserve;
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
  explicit JackEndpoint(unsigned int sample_rate, bool observe_reserve = false);
  ~JackEndpoint();
  JackEndpoint(const JackEndpoint &) = delete;
  JackEndpoint &operator=(const JackEndpoint &) = delete;

  // Both directions have one VM owner opposite the JACK process callback.
  [[nodiscard]] std::size_t send(std::span<const JackPcmFrame> frames) noexcept;
  [[nodiscard]] bool send_midi(std::span<const std::uint8_t> message,
                               std::optional<std::uint64_t> stream_frame) noexcept;
  [[nodiscard]] std::optional<JackMidiByte> receive() noexcept;
  [[nodiscard]] bool midi_pending() const noexcept;
  [[nodiscard]] JackStatus status() const noexcept;
  [[nodiscard]] JackPcmStatus pcm_status() const noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}
