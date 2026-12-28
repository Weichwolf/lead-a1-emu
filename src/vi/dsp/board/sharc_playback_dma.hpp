// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_sport_dma.hpp"

#include <array>
#include <cstdint>
#include <limits>

namespace lead_a1 {

// After handoff the two SPORT pairs and IDP are the only IOD0 producers.
// The owner captures requests in hardware arbitration order and schedules
// only selections, memory grants and the end of a descriptor load. There
// is no outstanding IO1, DM or PM request across this handoff.
class SharcPlaybackDma {
public:
  using Clock = std::uint64_t;
  static constexpr Clock never = std::numeric_limits<Clock>::max();

  explicit SharcPlaybackDma(SharcDmaFabric &fabric);

  // Called after a shift transfers ownership of one or both lanes.
  void port(unsigned number) noexcept {
    const auto first = (number ^ 1U) * 2;
    refresh(first);
    refresh(first + 1);
  }

  void external(Clock first);

  [[nodiscard]] Clock deadline() const noexcept { return due_; }

  [[nodiscard]] const SharcMemoryRequest *access_at(Clock at) const noexcept {
    if (at != due_ || selected_ == idle || at == chain_end_) { return nullptr; }
    return &access_;
  }

  // Retain any failed grant and its timestamp until a successful retry.
  void advance(Clock now);

private:
  static constexpr unsigned channels = 8;
  static constexpr unsigned input = 12;
  static constexpr unsigned idle = 31;
  static constexpr unsigned group_width = 4;
  SharcDmaFabric &fabric_;
  std::array<SharcSportDma *, channels> ports_{};
  unsigned requests_{};
  unsigned selected_{idle};
  unsigned head_{};
  unsigned parity_{};
  bool rotating_{};
  Clock due_{never};
  Clock chain_end_{};
  Clock origin_{};
  SharcMemoryRequest access_{};

  void refresh(unsigned number) noexcept {
    const auto &channel = *ports_[number];
    if (channel.request_pending()) { requests_ |= 1U << number; }
  }

  void select(Clock now);
  void grant(Clock now);
  void finish_chain();
};
}
