// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// PRUSS interrupt routing and software-triggered events. The board owns PSC
// transitions and the connection between host outputs and processors.
class PrussIntc final : public MemoryDevice {
public:
  explicit PrussIntc(ModuleState initial);
  void set_module_state(ModuleState state);
  void pulse(unsigned int event);
  [[nodiscard]] bool host_asserted(unsigned int host) const;

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr unsigned int event_count = 64;
  static constexpr unsigned int host_count = 10;
  static constexpr unsigned int host_map_bytes = 12;

  struct State {
    std::optional<bool> global_enable;
    std::optional<std::uint64_t> raw_status;
    std::optional<std::uint64_t> event_enable;
    std::optional<std::uint64_t> host_enable;
    std::array<std::optional<std::uint8_t>, event_count> channel_map;
    std::array<std::optional<std::uint8_t>, host_map_bytes> host_map;
    std::array<std::optional<std::uint32_t>, 2> polarity;
    std::array<std::optional<std::uint32_t>, 2> type;
  };

  [[nodiscard]] static std::uint32_t prioritized(const State &state, unsigned int host);
  [[nodiscard]] static std::uint64_t read_word(const State &state, std::uint32_t address);
  static void write_word(State &state, MemoryAccess access, std::uint32_t value);
  void require_enabled() const;
  ModuleState module_{ModuleState::disabled};
  State current_;
  std::optional<State> pending_;
};

}
