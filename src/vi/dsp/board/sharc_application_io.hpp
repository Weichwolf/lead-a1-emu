// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_dai_timing.hpp"
#include "vi/dsp/peripherals/sharc_dpi_routing.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <vector>

namespace lead_a1 {

class SharcApplicationIo {
public:
  enum class Cycle : std::uint8_t { instruction, waiting, read_response };

  explicit SharcApplicationIo(SharcMemory &memory);
  [[nodiscard]] bool mapped(std::uint32_t address) const noexcept;
  void add_layout(sharc::VariantLayout &layout, std::uint32_t storage) const;
  void bind_accesses(std::span<const sharc::AbsoluteDataAccess> accesses);
  [[nodiscard]] Cycle before_instruction(std::uint32_t pc);
  void advance(std::uint32_t cycles);

private:
  struct Device {
    Device(SharcIopBridge &bridge, SharcIoMapping mapping, MemoryDevice &target)
        : range(mapping), registers(target), port(bridge, mapping) {}

    SharcIoMapping range;
    MemoryDevice &registers;
    SharcIopPort port;
  };

  [[nodiscard]] std::optional<AccessKind> issue(std::uint32_t pc);

  static constexpr SharcIoMapping dpi_pins{.first_word = 0x1c10, .words = 3};
  static constexpr SharcIoMapping pdap_registers{.first_word = 0x24b0, .words = 0x21};
  static constexpr SharcIoMapping window{.first_word = dpi_pins.first_word,
                                         .words = pdap_registers.first_word + pdap_registers.words -
                                                  dpi_pins.first_word};

  SharcPower power_;
  SharcDaiEnable dai_enable_{power_};
  SharcDaiTiming dai_clock_{power_, SharcDaiTimingGroup::clock};
  SharcDaiTiming dai_frame_{power_, SharcDaiTimingGroup::frame};
  SharcDpiRouting dpi_pin_{SharcDpiGroup::pin};
  SharcDpiRouting dpi_enable_{SharcDpiGroup::enable};
  SharcPdap pdap_;
  SharcMemory peripheral_registers_;
  SharcIopBridge iop_;
  std::array<Device, 7> devices_;
  std::vector<sharc::AbsoluteDataAccess> accesses_;
};

}
