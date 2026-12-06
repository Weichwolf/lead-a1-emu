// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct EdmaFifoFrame {
  struct Endpoint {
    std::uint32_t address;
    std::int16_t array_index;
    bool fixed;
  };

  Endpoint source;
  Endpoint destination;
  std::uint16_t array_bytes;
  std::uint16_t arrays;
};

// AM1705 EDMA3 channel controller configuration and parameter RAM.
class Edma final : public MemoryDevice {
public:
  static constexpr std::uint32_t bytes = 0x5000;

  // The owner invokes this once for a hardware event. Its bus operation must
  // complete the frame or throw before publishing any data.
  [[nodiscard]] bool
  transfer_fifo(unsigned int channel, void *owner, void (*transfer)(void *, const EdmaFifoFrame &));

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::size_t region_count = 4;
  static constexpr std::size_t queue_register_count = 4;
  static constexpr std::size_t parameter_words = std::size_t{128} * 8;

  struct State {
    std::array<std::uint32_t, region_count> region_access{};
    std::array<std::uint32_t, queue_register_count> queues{};
    std::uint32_t events_enabled{};
    std::array<std::optional<std::uint32_t>, parameter_words> parameters{};
  };

  struct EventView {
    std::uint32_t offset;
    std::uint32_t mask;
  };

  [[nodiscard]] static EventView event_view(std::uint32_t address, const State &state);

  State current_;
  std::optional<State> pending_;
};

}
