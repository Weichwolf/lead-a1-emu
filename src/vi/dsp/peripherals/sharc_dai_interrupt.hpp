// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

class SharcPower;

struct SharcDaiInterruptState {
  std::uint32_t falling{};
  std::uint32_t rising{};
  std::uint32_t priority{};
  std::uint32_t high{};
  std::uint32_t low{};
  bool operator==(const SharcDaiInterruptState &) const = default;
};

class SharcDaiInterrupt final : public MemoryDevice {
public:
  static constexpr std::uint32_t first_word = 0x2480;
  static constexpr std::uint32_t word_count = 14;

  explicit SharcDaiInterrupt(SharcPower &power, SharcDaiInterruptState initial = {});
  [[nodiscard]] SharcDaiInterruptState state() const;
  // The clocked DMA owner supplies completed channel events, bit 0 through 7.
  void complete_idp_dma(std::uint8_t channels) noexcept;

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct Transaction {
    SharcDaiInterruptState registers;
    std::uint32_t high_events{};
    std::uint32_t low_events{};
  };

  void require_clock() const;
  [[nodiscard]] SharcDaiInterruptState &working();

  SharcPower &power_;
  SharcDaiInterruptState current_;
  std::optional<Transaction> staged_;
};

}
