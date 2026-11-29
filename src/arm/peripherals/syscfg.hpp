// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// TI AM1705 SYSCFG boot inputs and SPI PINMUX registers in the privileged
// power-on profile. The board supplies the sampled pins at reset release.
class Syscfg final : public MemoryDevice {
public:
  explicit Syscfg(std::optional<std::uint16_t> pins = std::nullopt);

  void latch(std::optional<std::uint16_t> pins);
  [[nodiscard]] std::uint16_t spi_output_mask(unsigned int controller) const;
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  enum class Protection : std::uint8_t { locked, first_key, unlocked };

  struct State {
    std::uint32_t kick0{};
    std::uint32_t kick1{};
    std::array<std::uint32_t, 3> pinmux{};
    Protection protection{Protection::locked};
  };

  std::optional<std::uint16_t> pins_;
  State current_;
  std::optional<State> pending_;
};

// SPRABA4C Table 6, SPI flash rows only. SPI EEPROM and slave boot are distinct.
[[nodiscard]] std::optional<unsigned int> spi_flash_boot_controller(std::uint16_t pins);

}
