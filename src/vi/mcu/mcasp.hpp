// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

struct McaspSerialLines {
  std::optional<bool> clock;
  std::optional<bool> frame;
  std::optional<bool> receive;
};

// McASP configuration, synchronous TDM and its two DMA FIFOs.
class Mcasp final : public MemoryDevice {
public:
  static constexpr std::uint32_t bytes = 0x2004;

  struct StableSerialOutput {
    std::optional<bool> data;
  };

  void sample_aclkx(std::optional<bool> input);
  // Publish the last supplied clock level at a direct-transport ARM access.
  void publish_aclkx_level(bool level) noexcept;

  struct SerialControlWait {
    unsigned int rising_edges{};
    unsigned int following_samples{};
    bool operator==(const SerialControlWait &) const = default;
  };

  [[nodiscard]] std::optional<SerialControlWait> serial_control_wait() const noexcept;
  [[nodiscard]] bool tdm_released() const noexcept;
  // The earlier serializer FIFO deadline is serviced before advancing the latch.
  void advance_serial_controls(bool clock_level, SerialControlWait elapsed);

  // Certify a repeated sample that leaves the serializer and local FIFOs
  // unchanged. The board still owns DMA requests and interrupt publication.
  [[nodiscard]] std::optional<StableSerialOutput>
  stable_serial_output(McaspSerialLines lines) const noexcept;
  [[nodiscard]] std::optional<bool> observe(McaspSerialLines lines);
  // The caller schedules word boundaries and any intervening FIFO handoffs.
  // A disabled transmit direction has no word. Inactive slots transmit zero.
  [[nodiscard]] std::optional<std::uint32_t> begin_tdm_word(bool frame_start);
  void complete_tdm_word(std::optional<std::uint32_t> received);
  [[nodiscard]] bool serial_fifo_service_pending() const noexcept;
  void service_serial_fifos();
  [[nodiscard]] unsigned private_tdm_words() const noexcept;
  [[nodiscard]] bool dma_requested(bool transmitting) const noexcept;
  [[nodiscard]] bool interrupt_pending() const noexcept;
  void dma_write(std::span<const std::uint32_t> words);
  void dma_read(std::span<std::uint32_t> words);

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
    std::array<std::uint32_t, 64> receive_words{};
    std::size_t receive_head{};
    std::size_t receive_level{};
    std::optional<std::uint32_t> receive_buffer;
  };

  struct Tdm {
    std::optional<bool> frame;
    std::uint32_t receive_word{};
    std::uint32_t transmit_word{};
    unsigned int slot{};
    unsigned int bit{};
    bool receiving{};
    bool transmitting{};
    bool active{};
    bool word_started{};
    bool output{};
  };

  void request_reset(State &state, std::uint32_t requested) const;
  static void configure_fifo(State &state, bool transmitting, std::uint32_t value);
  [[nodiscard]] bool transmit_refill_required() const noexcept;
  [[nodiscard]] std::optional<std::uint32_t> receive_fifo_input() const noexcept;
  [[nodiscard]] std::optional<bool> serial_output() const noexcept;
  [[nodiscard]] bool receives_current_slot() const noexcept;
  void latch_serial_controls() noexcept;
  void start_serial_frame();
  void start_serial_word();
  void finish_serial_word(std::uint32_t received);

  State current_;
  Tdm tdm_;
  std::optional<bool> clock_;
  std::uint32_t latched_control_{};
  std::optional<StableSerialOutput> held_output_;
  std::optional<State> pending_;
};

}
