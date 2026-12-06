// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

// AM17xx UART register state and one-byte non-FIFO receiver.
class Uart final : public MemoryDevice {
public:
  bool receive(std::uint8_t byte);
  [[nodiscard]] bool receive_interrupt() const noexcept;
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct State {
    std::uint32_t dll{};
    std::uint32_t dlh{};
    std::uint32_t fifo_control{};
    std::uint32_t line_control{};
    std::uint32_t modem_control{};
    std::uint32_t power{};
    std::uint32_t mode{};
    std::uint8_t receiver_byte{};
    bool receive_interrupt_enabled{};
    bool data_ready{};
    bool overrun{};
  };

  State current_;
  std::optional<State> pending_;
};

}
