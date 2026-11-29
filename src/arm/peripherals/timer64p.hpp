// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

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
  [[nodiscard]] TimerMatches clock();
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
  };

  State current_;
  std::optional<State> pending_;
};

}
