// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

enum class PscInstance : std::uint8_t { psc0, psc1 };
enum class ModuleState : std::uint8_t { reset_disabled, sync_reset, disabled, enabled };

// AM1705 always-on domain subset for the SPI LPSC on each controller.
// The board owns transition timing and delivers completion explicitly.
class Psc final : public MemoryDevice {
public:
  explicit Psc(PscInstance instance, std::optional<std::uint32_t> idle_ptcmd_sample = {});

  [[nodiscard]] bool transitioning() const { return current_.in_transition; }

  [[nodiscard]] ModuleState spi_state() const { return current_.applied; }

  void complete_transition();

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct State {
    ModuleState requested{ModuleState::reset_disabled};
    ModuleState applied{ModuleState::reset_disabled};
    bool in_transition{};
  };

  unsigned int spi_module_;
  std::optional<std::uint32_t> idle_ptcmd_sample_;
  State current_;
  std::optional<State> pending_;
};

}
