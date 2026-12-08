// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

// AM17xx UART register state with non-FIFO receive and 8N1 transmit.
class Uart final : public MemoryDevice {
public:
  explicit Uart(unsigned int input_clock_period) : input_clock_period_(input_clock_period) {}

  struct TransmittedByte {
    std::uint64_t completed_at;
    std::uint8_t value;
  };

  bool receive(std::uint8_t byte);
  [[nodiscard]] bool receive_interrupt() const noexcept;
  [[nodiscard]] bool transmit_active() const noexcept;
  [[nodiscard]] std::optional<std::uint64_t> schedule_transmit(std::uint64_t cycles);
  [[nodiscard]] TransmittedByte complete_transmit(std::uint64_t cycles);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct HoldingRegister {
    std::uint64_t duration;
    std::uint8_t value;
  };

  struct State {
    std::uint32_t dll{};
    std::uint32_t dlh{};
    std::uint32_t fifo_control{};
    std::uint32_t line_control{};
    std::uint32_t modem_control{};
    std::uint32_t power{};
    std::uint32_t mode{};
    std::optional<HoldingRegister> transmit_hold;
    std::optional<TransmittedByte> transmit_shift;
    std::uint8_t receiver_byte{};
    bool receive_interrupt_enabled{};
    bool data_ready{};
    bool overrun{};
  };

  void write_transmit(State &state, std::uint8_t byte) const;

  const unsigned int input_clock_period_;
  State current_;
  std::optional<State> pending_;
};

}
