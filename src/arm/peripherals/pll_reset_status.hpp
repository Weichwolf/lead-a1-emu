// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

enum class PllResetCause : std::uint8_t { power_on = 1, external_warm = 2, pll_software = 4 };

// TI AM1705 PLLC RSTYPE. The board delivers the winning reset at the
// deassertion boundary. Clock and reset control registers have separate owners.
class PllResetStatus final : public MemoryDevice {
public:
  void latch(PllResetCause cause);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  std::optional<PllResetCause> cause_;
  bool active_{};
};

}
