// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/panel_scan_port.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/board/spi_nor_link.hpp"
#include "vi/board/spi_sharc_bus.hpp"
#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/sharc_startup.hpp"
#include "vi/mcu/aintc.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/i2c.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/pruss_intc.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/mcu/spi.hpp"
#include "vi/mcu/syscfg.hpp"
#include "vi/mcu/timer64p.hpp"
#include "vi/mcu/uart.hpp"
#include "vi/mcu/usb.hpp"
#include "vi/memory.hpp"

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstdint>
#include <exception>
#include <optional>
#include <sharc/core.hpp>
#include <string_view>
#include <vector>

namespace lead_a1 {

struct McuIoFault {
  std::string_view operation;
  MemoryAccess access;
  std::exception_ptr cause;
};

class McuStartupIo {
public:
  explicit McuStartupIo(PllResetCause cause);
  [[nodiscard]] armv5::Io callbacks();

  void bind_core(armv5::Core &mcu) noexcept { mcu_ = &mcu; }

  void bind_dsps(std::array<sharc::Core, 2> &dsps);

  void arm_boundary(std::uint64_t cycles);
  [[nodiscard]] std::optional<std::uint64_t> next_event_cycle() const;
  [[nodiscard]] bool interrupt_pending() const;
  [[nodiscard]] std::optional<armv5::InterruptRequest> ready_interrupt() const;

  [[nodiscard]] const std::optional<McuIoFault> &fault() const noexcept { return fault_; }

  [[nodiscard]] std::uint64_t completed() const noexcept { return completed_; }

private:
  struct Device {
    std::uint32_t base;
    std::uint32_t size;
    MemoryDevice *registers;
  };

  struct Dsp {
    Dsp();

    static constexpr SharcIoMapping power_mapping{.first_word = sharc_pmctl1_word, .words = 1};
    static constexpr SharcIoMapping dai_enable_mapping{.first_word = sharc_dai_enable_first_word,
                                                       .words = sharc_dai_enable_word_count};
    static constexpr SharcIoMapping iop_window{.first_word = power_mapping.first_word,
                                               .words = dai_enable_mapping.first_word +
                                                        dai_enable_mapping.words -
                                                        power_mapping.first_word};
    SharcControl control{true};
    SharcSpi spi{SharcSpiSlaveBootReference{}};
    SharcSpiPort port{spi};
    SharcPower power;
    SharcDaiEnable dai_enable{power};
    SharcMemory memory;
    SharcMemory peripheral_registers;
    SharcIopBridge iop{memory, peripheral_registers, iop_window};
    SharcIopPort power_port{iop, power_mapping};
    SharcIopPort dai_enable_port{iop, dai_enable_mapping};
    SharcMemoryBus ram_bus{memory, SharcPeripheralPhase::active};
    SharcStartup startup{memory, control, iop, power, dai_enable};
  };

  struct DspBoundary {
    unsigned int transport;
    std::uint64_t cycles;
  };

  static bool
  read(void *owner, std::uint32_t address, unsigned int width, std::uint32_t &value) noexcept;
  static bool
  write(void *owner, std::uint32_t address, unsigned int width, std::uint32_t value) noexcept;
  static bool
  swap(void *owner, std::uint32_t address, unsigned int width, std::uint32_t &value) noexcept;
  [[nodiscard]] bool access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept;
  void dispatch(BoardEvent event);
  void dispatch_sharc(BoardEvent event);
  void complete_event(BoardEvent event, std::optional<std::uint64_t> following);
  void schedule_usb(std::uint64_t cycles);
  void schedule_spi(std::uint64_t cycles);
  void publish_spi_events(DspBoundary boundary);
  [[nodiscard]] bool advance_spi_dma(unsigned int transport);
  void sample_sharc_handshake(unsigned int transport, sharc::Core &core);
  [[nodiscard]] std::optional<unsigned int> advance_spi();
  void pulse_timer(TimerMatches matches, unsigned int source12);
  [[nodiscard]] bool event_faulted() const noexcept;
  [[nodiscard]] bool timer_clock_enabled() const noexcept;

  static constexpr std::uint32_t pll_base = 0x01c11000;
  static constexpr std::uint32_t aintc_base = 0xfffee000;
  static constexpr std::uint32_t psc_base = 0x01c10000;
  static constexpr std::uint32_t syscfg_base = 0x01c14000;
  static constexpr std::uint32_t pruss_base = 0x01c34000;
  static constexpr std::uint32_t timer0_base = 0x01c20000;
  static constexpr std::uint32_t timer1_base = 0x01c21000;
  static constexpr std::uint32_t spi0_base = 0x01c41000;
  static constexpr std::uint32_t uart1_base = 0x01d0c000;
  static constexpr std::uint32_t usb0_base = 0x01e00000;
  static constexpr std::uint32_t i2c1_base = 0x01e28000;
  static constexpr std::uint32_t gpio_base = 0x01e26000;
  static constexpr std::uint32_t panel_base = 0x60000000;
  static constexpr unsigned int gpio_register_pins = 144;
  PllResetStatus pll_;
  Aintc aintc_{Aintc::reset_reference()};
  Psc psc_{PscInstance::psc0, 0, {.spi = ModuleState::enabled}};
  PrussIntc pruss_{ModuleState::reset_disabled};
  Timer64p timer0_;
  Timer64p timer1_;
  Gpio gpio_{Gpio::reset_reference(gpio_register_pins)};
  PanelScanPort panel_;
  Spi spi0_{{.chip_selects = 1, .previous_hold = false}};
  SpiNorLink spi_nor_;
  std::array<Dsp, 2> dsp_devices_;
  SpiSharcBus spi_bus_;
  bool dsp_reset_released_{};
  I2c i2c1_{{.scl = true, .sda = true}};
  Uart uart1_;
  Syscfg syscfg_;
  Usb usb0_;
  std::array<Device, 13> devices_{{{.base = pll_base, .size = 0x1000, .registers = &pll_},
                                   {.base = aintc_base, .size = 0x2000, .registers = &aintc_},
                                   {.base = psc_base, .size = 0x1000, .registers = &psc_},
                                   {.base = syscfg_base, .size = 0x1000, .registers = &syscfg_},
                                   {.base = pruss_base, .size = 0x1000, .registers = &pruss_},
                                   {.base = timer0_base, .size = 0x1000, .registers = &timer0_},
                                   {.base = timer1_base, .size = 0x1000, .registers = &timer1_},
                                   {.base = spi0_base, .size = 0x1000, .registers = &spi0_},
                                   {.base = uart1_base, .size = 0x1000, .registers = &uart1_},
                                   {.base = usb0_base, .size = 0x1000, .registers = &usb0_},
                                   {.base = i2c1_base, .size = 0x1000, .registers = &i2c1_},
                                   {.base = gpio_base, .size = 0x1000, .registers = &gpio_},
                                   {.base = panel_base, .size = 8, .registers = &panel_}}};
  static constexpr unsigned int event_sources = 9;
  BoardScheduler scheduler_{BoardScheduleState{.sources = std::vector<BoardSource>(event_sources)}};
  armv5::Core *mcu_{};
  std::array<sharc::Core, 2> *dsps_{};
  std::optional<McuIoFault> fault_;
  std::uint64_t completed_{};
};

}
