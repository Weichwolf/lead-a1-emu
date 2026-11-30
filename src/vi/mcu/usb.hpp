// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// Idle AM17xx USB0 wrapper and endpoint configuration. The board delivers reset completion.
class Usb final : public MemoryDevice {
public:
  [[nodiscard]] bool resetting() const noexcept { return current_.resetting; }

  void complete_reset();

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct Fifo {
    std::uint32_t maximum_packet{};
    std::uint32_t size{};
    std::uint32_t address{};
  };

  struct Endpoint {
    Fifo tx;
    Fifo rx;
  };

  static constexpr unsigned int endpoint_count = 5;
  static constexpr std::uint32_t power_at_reset = 0x20;

  struct State {
    std::uint32_t control{};
    std::uint32_t power{power_at_reset};
    std::uint32_t interrupt_mask{};
    std::uint32_t pending_interrupts{};
    std::uint32_t tx_interrupt_enable{};
    std::uint32_t rx_interrupt_enable{};
    std::uint32_t bus_interrupt_enable{};
    std::uint32_t index{};
    std::array<Endpoint, endpoint_count> endpoints{};
    bool resetting{};
  };

  [[nodiscard]] static std::uint32_t read_endpoint(const Endpoint &endpoint, MemoryAccess access);
  static void write_endpoint(Endpoint &endpoint, MemoryAccess access, std::uint32_t value);

  State current_{};
  std::optional<State> pending_;
};

}
