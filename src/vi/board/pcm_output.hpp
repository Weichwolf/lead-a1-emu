// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct PcmOutputHalfFrame {
  std::array<std::uint32_t, 2> words{};
  std::uint64_t completed_at{};
  bool operator==(const PcmOutputHalfFrame &) const = default;
};

struct PcmOutputFrame {
  PcmOutputHalfFrame high;
  PcmOutputHalfFrame low;
  bool operator==(const PcmOutputFrame &) const = default;
};

// Collect the two completed word groups in firmware channel order.
class PcmFrameAssembler {
public:
  void synchronize_half(bool high) noexcept;
  [[nodiscard]] std::optional<PcmOutputFrame> begin_half(bool high) noexcept;
  void complete_half(bool high, PcmOutputHalfFrame half) noexcept;

private:
  std::optional<bool> phase_;
  std::optional<PcmOutputHalfFrame> high_;
  std::optional<PcmOutputHalfFrame> half_;
  bool synchronized_{};
};

}
