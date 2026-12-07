// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

enum class PscInstance : std::uint8_t { psc0, psc1 };
enum class ModuleState : std::uint8_t { reset_disabled, sync_reset, disabled, enabled };

struct PscModuleStates {
  ModuleState spi{ModuleState::reset_disabled};
  ModuleState pru{ModuleState::reset_disabled};
  ModuleState ehrpwm{ModuleState::reset_disabled};
};

// AM1705 always-on domain subset for SPI, PRUSS and eHRPWM.
// The board owns transition timing and delivers completion explicitly.
class Psc final : public MemoryDevice {
public:
  explicit Psc(PscInstance instance,
               std::optional<std::uint32_t> idle_ptcmd_sample = {},
               PscModuleStates initial = {});

  [[nodiscard]] bool transitioning() const { return current_.in_transition; }

  [[nodiscard]] ModuleState spi_state() const { return current_.modules[0].applied; }

  [[nodiscard]] std::optional<ModuleState> pru_state() const;
  [[nodiscard]] std::optional<ModuleState> ehrpwm_state() const;

  void complete_transition();

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct Module {
    ModuleState requested;
    ModuleState applied;

    [[nodiscard]] bool transitioning() const { return requested != applied; }
  };

  struct State {
    std::array<Module, 3> modules;
    bool in_transition{};
  };

  [[nodiscard]] std::optional<std::size_t> module_index(MemoryAccess access,
                                                        std::uint32_t base) const;
  unsigned int spi_module_;
  bool is_psc0_;
  std::optional<std::uint32_t> idle_ptcmd_sample_;
  State current_;
  std::optional<State> pending_;
};

}
