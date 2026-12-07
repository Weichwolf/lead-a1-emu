// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

// AM1705 eHRPWM time base and output B for the startup up-count profile.
// The board supplies SYSCLK2 clocks only while the time-base gate is open.
class Ehrpwm final : public MemoryDevice {
public:
  static constexpr std::uint32_t bytes = 0x20;

  void reset();
  void advance(std::uint64_t input_clocks);

  [[nodiscard]] std::optional<bool> output_b() const noexcept { return current_.output_b; }

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::uint16_t reset_time_control = 0x0083;

  struct State {
    std::uint16_t time_control{reset_time_control};
    std::uint16_t counter{};
    std::uint16_t period{};
    std::uint16_t compare_control{};
    std::uint16_t compare_b{};
    std::uint16_t action_b{};
    std::uint32_t phase{};
    std::optional<bool> output_b;
  };

  State current_;
  std::optional<State> pending_;
};

}
