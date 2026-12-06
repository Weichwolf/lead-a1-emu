// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

class PruControl final : public MemoryDevice {
public:
  void set_module_state(ModuleState state);
  [[nodiscard]] bool reset_pending() const noexcept;
  void complete_reset() noexcept;
  [[nodiscard]] bool instruction_enabled() const noexcept;

  [[nodiscard]] bool running() const noexcept { return running_; }

  [[nodiscard]] std::optional<std::uint16_t> running_pc() const noexcept {
    if (running_) { return pc_; }
    return std::nullopt;
  }

  void retire(std::uint16_t pc, bool halted) noexcept;

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::uint32_t software_reset_n = 1;

  void require_enabled() const;
  void apply(std::uint32_t control) noexcept;
  ModuleState module_{ModuleState::reset_disabled};
  std::uint16_t pc_{};
  bool running_{};
  std::uint32_t control_{software_reset_n};
  std::optional<std::uint32_t> pending_;
};

}
