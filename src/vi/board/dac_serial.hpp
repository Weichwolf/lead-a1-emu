// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct DacSerialPins {
  std::optional<bool> clock;
  std::optional<bool> frame;
  std::array<std::optional<bool>, 2> data;
};

struct DacSerialHalfFrame {
  std::array<std::uint32_t, 2> words{};
  std::uint64_t last_edge{};
  bool operator==(const DacSerialHalfFrame &) const = default;
};

struct DacSerialFrame {
  DacSerialHalfFrame high;
  DacSerialHalfFrame low;
  bool operator==(const DacSerialFrame &) const = default;
};

// Two left-justified stereo lanes with 32 bit clocks per frame half.
// Words remain in wire order and precision. The owner supplies the timestamp.
class DacSerial {
public:
  [[nodiscard]] bool can_repeat_sample(DacSerialPins pins) const noexcept {
    return clock_.has_value() && pins.clock == clock_;
  }

  [[nodiscard]] std::optional<DacSerialFrame> sample(DacSerialPins pins,
                                                     std::uint64_t timestamp) noexcept;
  void synchronize_half(bool high) noexcept;
  [[nodiscard]] std::optional<DacSerialFrame> begin_half(bool high) noexcept;
  void complete_half(bool high, DacSerialHalfFrame half) noexcept;

private:
  [[nodiscard]] std::optional<DacSerialFrame>
  shift(bool frame, std::array<bool, 2> data, std::uint64_t timestamp) noexcept;
  void lose_frame() noexcept;

  std::optional<bool> clock_;
  std::optional<bool> phase_;
  std::optional<DacSerialHalfFrame> high_;
  DacSerialHalfFrame half_;
  unsigned int bits_{};
  bool synchronized_{};
};

}
