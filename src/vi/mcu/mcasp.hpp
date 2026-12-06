// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

// Reset and FIFO configuration subset before serial clocks are supplied.
class Mcasp final : public MemoryDevice {
public:
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::uint16_t fifo_reset = 0x1004;

  struct State {
    std::uint16_t write_fifo{fifo_reset};
    std::uint16_t read_fifo{fifo_reset};
  };

  State current_{};
  std::optional<State> pending_;
};

}
