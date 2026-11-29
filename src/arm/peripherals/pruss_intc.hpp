// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "arm/peripherals/psc.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// Configuration registers used during PRUSS initialization. The board owns
// PSC transitions. Pending events and interrupt delivery are separate work.
class PrussIntc final : public MemoryDevice {
public:
  explicit PrussIntc(ModuleState initial);
  void set_module_state(ModuleState state);

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr unsigned int host_map_bytes = 12;

  struct State {
    std::optional<bool> global_enable;
    std::array<std::optional<std::uint8_t>, host_map_bytes> host_map;
    std::array<std::optional<std::uint32_t>, 2> polarity;
    std::array<std::optional<std::uint32_t>, 2> type;
  };

  void require_enabled() const;
  ModuleState module_{ModuleState::disabled};
  State current_;
  std::optional<State> pending_;
};

}
