// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

// TI AM1705 SYSCFG BOOTCFG in the privileged reset profile. The board
// supplies the sampled pins at reset release.
class BootConfig final : public MemoryDevice {
public:
  explicit BootConfig(std::optional<std::uint16_t> pins);

  void latch(std::optional<std::uint16_t> pins);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  std::optional<std::uint16_t> pins_;
  bool active_{};
};

// SPRABA4C Table 6, SPI flash rows only. SPI EEPROM and slave boot are distinct.
[[nodiscard]] std::optional<unsigned int> spi_flash_boot_controller(std::uint16_t pins);

}
