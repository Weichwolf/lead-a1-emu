// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct TimerMatches {
  bool timer12{};
  bool timer34{};
};

// AM1705 Timer Plus from hardware reset. The board owns the AUXCLK cadence
// and delivery of each period match to the interrupt and DMA fabric.
class Timer64p final : public MemoryDevice {
public:
  [[nodiscard]] bool clock_enabled() const noexcept;
  [[nodiscard]] TimerMatches clock();
  // Number of AUXCLK rising edges through the next compare output.
  [[nodiscard]] std::optional<std::uint64_t> next_match() const noexcept;
  // Match-free elapsed clocks update counter and divider readback.
  [[nodiscard]] bool advance_quiet(std::uint64_t clocks) noexcept;
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct State {
    std::array<std::uint32_t, 2> counter{};
    std::array<std::uint32_t, 2> period{};
    std::uint32_t control{};
    std::uint32_t global{};
    bool output12{};

    [[nodiscard]] bool running12() const noexcept;
    [[nodiscard]] bool running34() const noexcept;
  };

  State current_;
  std::optional<State> pending_;
};

}
