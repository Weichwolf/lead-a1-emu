// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/spi.hpp"

#include <optional>

namespace lead_a1 {

struct SpiSharcWiring {
  unsigned int bank{};
  unsigned int select_pin{};
  unsigned int clock_pin{};
  unsigned int mosi_pin{};
  bool active_low{};
  // Explicit weak board input, used only when the master's SCLK pad is HiZ.
  std::optional<bool> clock_pull{std::nullopt};
  // Explicit weak board input, used only when the GPIO select pad is HiZ.
  std::optional<bool> select_pull{std::nullopt};
  bool operator==(const SpiSharcWiring &) const = default;
};

// Single-owner logical wires, not a clock source, DMA grant or Nord pinout.
// Devices outlive the connection. Observe committed control lines before input()
// and again after each actual master event. Failed observations require repair
// and retry at that same boundary, before another event or guest instruction.
class SpiSharcLink final {
public:
  SpiSharcLink(Spi &master, Gpio &gpio, SharcMemory &memory, SpiSharcWiring wiring);

  [[nodiscard]] SpiSharcWiring wiring() const { return wiring_; }

  // Resolve the current input levels without clocking the receiver.
  [[nodiscard]] SharcBootLines lines() const;
  [[nodiscard]] bool selected() const;
  [[nodiscard]] std::optional<bool> gpio_selection() const;

  void observe(SharcSpiBoot &boot) const;
  void observe(SharcSpi &runtime) const;
  void check_observe(const SharcSpi &runtime) const;
  // Returns samples for the master's next event; unused MISO is not queried.
  // An explicit weak MISO pull applies only when the actual slave is undriven.
  // Unknown driven data diagnoses in the slave; it never falls back to a pull.
  [[nodiscard]] SpiInput input(const SharcSpiBoot &boot, std::optional<bool> miso_pull) const;
  [[nodiscard]] SpiInput input(const SharcSpi &runtime, std::optional<bool> miso_pull) const;

private:
  Spi &master_;
  Gpio &gpio_;
  SharcMemory &memory_;
  SpiSharcWiring wiring_;
};

}
