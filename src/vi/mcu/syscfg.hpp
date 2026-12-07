// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

// TI AM1705 SYSCFG boot inputs and SPI PINMUX registers in the privileged
// power-on profile. The board supplies the sampled pins at reset release.
class Syscfg final : public MemoryDevice {
public:
  static constexpr std::uint32_t cfgchip1_offset = 0x180;

  explicit Syscfg(std::optional<std::uint16_t> pins = std::nullopt, bool usb_vbus = false);

  void latch(std::optional<std::uint16_t> pins);
  [[nodiscard]] bool usb_phy_can_lock() const noexcept;

  [[nodiscard]] bool usb_phy_locked() const noexcept { return current_.usb_phy_locked; }

  [[nodiscard]] bool pwm_timebase_enabled() const noexcept { return current_.pwm_timebase; }

  void complete_usb_phy_lock();
  [[nodiscard]] std::uint16_t spi_output_mask(unsigned int controller) const;
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  static constexpr std::uint32_t usb_reset_configuration = 0xef00;
  enum class Protection : std::uint8_t { locked, first_key, unlocked };

  struct State {
    std::uint32_t kick0{};
    std::uint32_t kick1{};
    std::array<std::uint32_t, 3> pinmux{};
    std::uint32_t usb_config{usb_reset_configuration};
    bool usb_phy_locked{};
    bool pwm_timebase{};
    Protection protection{Protection::locked};
  };

  std::optional<std::uint16_t> pins_;
  bool usb_vbus_;
  State current_;
  std::optional<State> pending_;
};

// SPRABA4C Table 6, SPI flash rows only. SPI EEPROM and slave boot are distinct.
[[nodiscard]] std::optional<unsigned int> spi_flash_boot_controller(std::uint16_t pins);

}
