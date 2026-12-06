// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// Configuration and FIFO priming before TDM frame synchronization.
class Mcasp final : public MemoryDevice {
public:
  static constexpr std::uint32_t bytes = 0x2004;

  void sample_aclkx(std::optional<bool> input) noexcept;

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::uint16_t fifo_reset = 0x1004;
  static constexpr std::uint32_t transmit_clock_reset = 0x60;

  struct State {
    std::uint32_t pin_function{};
    std::uint32_t pin_direction{};
    std::uint32_t requested_control{};
    unsigned int sync_edges{};
    unsigned int sync_ticks{};
    std::uint32_t write_fifo{fifo_reset};
    std::uint32_t read_fifo{fifo_reset};
    std::array<std::uint32_t, 7> receive_format{0, 0, 0, 0x20, 0x8000, 0, 0};
    std::array<std::uint32_t, 7> transmit_format{0, 0, 0, transmit_clock_reset, 0x8000, 0, 0};
    std::array<std::uint32_t, 16> serializers{};
    std::uint32_t receive_status{};
    std::uint32_t transmit_status{};
    std::array<std::uint32_t, 64> transmit_words{};
    std::size_t transmit_head{};
    std::size_t transmit_level{};
    std::optional<std::uint32_t> transmit_buffer;
  };

  void request_reset(State &state, std::uint32_t requested) const;
  static void configure_fifo(State &state, bool transmitting, std::uint32_t value);

  State current_;
  std::optional<bool> clock_;
  std::uint32_t latched_control_{};
  std::optional<State> pending_;
};

}
