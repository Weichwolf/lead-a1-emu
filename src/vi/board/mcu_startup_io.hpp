// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/contact_scan_port.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/board/midi_serial.hpp"
#include "vi/board/panel_adc.hpp"
#include "vi/board/panel_scan_port.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/board/spi_nor_link.hpp"
#include "vi/board/spi_sharc_bus.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/sharc_startup.hpp"
#include "vi/mcu/aintc.hpp"
#include "vi/mcu/edma.hpp"
#include "vi/mcu/ehrpwm.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/i2c.hpp"
#include "vi/mcu/mcasp.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/pru_control.hpp"
#include "vi/mcu/pru_ram.hpp"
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
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <string_view>
#include <vector>

namespace lead_a1 {

struct McuIoFault {
  std::string_view operation;
  MemoryAccess access;
  std::exception_ptr cause;
};

enum class PanelStartupInput : std::uint8_t { reference, a1r_alternate, a1r_contact_scan };

struct StartupStorageInput {
  EepromInput eeprom;
  std::span<const std::byte> firmware_bundle;
};

class McuStartupIo {
public:
  using DacSink = void (*)(void *, const DacSerialFrame &) noexcept;
  using Uart1TransmitSink = void (*)(void *, const Uart::TransmittedByte &) noexcept;

  explicit McuStartupIo(PllResetCause cause,
                        PanelStartupInput panel = PanelStartupInput::reference,
                        StartupStorageInput storage = {});
  [[nodiscard]] armv5::Io callbacks();

  void bind_core(armv5::Core &mcu) noexcept { mcu_ = &mcu; }

  void bind_dsps(std::array<sharc::Core, 2> &dsps);
  void bind_pru_system_ram(PruSystemRam ram) noexcept;

  void sample_contact(std::uint8_t selector, std::optional<std::uint16_t> value) {
    contacts_.sample(selector, value);
  }

  void bind_mcasp_dma(std::span<const armv5::Memory::Region> ram) noexcept;
  void bind_dac(void *owner, DacSink sink) noexcept;
  [[nodiscard]] std::uint64_t direct_serial_words() const noexcept;
  [[nodiscard]] std::uint64_t longest_paired_native_grant() const noexcept;

  void select_audio_clock(std::uint32_t sample_rate);
  void
  select_sharc_execution(bool group_application, BoardTrace trace = {}, bool direct_serial = false);

  [[nodiscard]] bool mcasp_streaming() const noexcept {
    return mcasp_rx_serviced_ && mcasp_tx_serviced_;
  }

  [[nodiscard]] std::uint64_t sharc_reference_serial_dispatches() const noexcept;

  struct PeriodicDispatches {
    std::uint64_t sharc{};
    std::uint64_t serial{};
    std::uint64_t pru{};
    std::uint64_t auxclk{};
  };

  [[nodiscard]] PeriodicDispatches periodic_dispatches() const noexcept { return periodic_; }

  [[nodiscard]] std::uint64_t scheduled_dac_boundaries() const noexcept {
    return dsp_devices_.front().application.scheduled_dac_boundaries();
  }

  [[nodiscard]] std::uint64_t scheduled_sport_slots() const noexcept {
    return dsp_devices_.front().application.scheduled_sport_slots();
  }

  void queue_uart1_receive(MidiSerialTiming timing, std::span<const std::uint8_t> bytes);

  void bind_uart1_read(void *owner, Uart::ReceiveReadSink sink) noexcept {
    uart1_.bind_receive_read(owner, sink);
  }

  void bind_uart1_transmit(void *owner, Uart1TransmitSink sink) noexcept;
  void arm_boundary(std::uint64_t cycles);
  void publish_arm_grant(std::uint64_t core_start, std::uint64_t core_end) noexcept;
  [[nodiscard]] armv5::RunResult run_arm_until(std::uint64_t deadline, armv5::InterruptLines lines);
  [[nodiscard]] std::optional<std::uint64_t> next_event_cycle() const;
  [[nodiscard]] std::optional<std::uint64_t> next_arm_event_cycle();
  [[nodiscard]] std::optional<std::uint64_t> cs3_write_completion() const;
  [[nodiscard]] std::span<const std::byte> eeprom_image() const noexcept;
  [[nodiscard]] bool interrupt_pending() const;
  [[nodiscard]] armv5::InterruptLines interrupt_lines() const;

  [[nodiscard]] std::optional<armv5::InterruptRequest> ready_interrupt() const {
    return ready_interrupt(interrupt_lines());
  }

  [[nodiscard]] std::optional<armv5::InterruptRequest>
  ready_interrupt(armv5::InterruptLines lines) const;

  [[nodiscard]] const std::optional<McuIoFault> &fault() const noexcept { return fault_; }

  [[nodiscard]] std::uint64_t completed() const noexcept { return completed_; }

  [[nodiscard]] std::array<std::optional<std::uint16_t>, 2> pru_running_pcs() const noexcept {
    return {prus_.front().running_pc(arm_cycles_), prus_.back().running_pc(arm_cycles_)};
  }

private:
  friend struct PairedArmGrantFixture;
  friend struct PairedRamGrantFixture;

  struct Device {
    std::uint32_t base;
    std::uint32_t size;
    MemoryDevice *registers;
    bool yield_after_write{};
    const I2c *i2c_controller{};
  };

  struct Dsp {
    Dsp();

    struct Grant;

    struct ApplicationGrant {
      sharc::Core *core{};
      SharcStartup *startup{};
      std::uint32_t clocks{};
      SharcStartup::ApplicationProgress result{};
    };

    static void execute_application_grant(void *job);
    static void execute_grant(void *job);
    [[nodiscard]] SharcWorker &execution_owner();

    struct DmaTrace {
      BoardTrace sink{};
      std::uint64_t tick{};
      std::uint8_t transport{};
      BoardTraceKind kind{BoardTraceKind::boot_dma};

      [[nodiscard]] SharcMemoryBus::CompletionTrace completions() noexcept;
    } dma_trace;

    SharcControl control{true};
    SharcSpi spi{SharcSpiSlaveBootReference{}};
    SharcSpiPort port{spi};
    SharcMemory memory;
    SharcApplicationIo application{memory, port};
    SharcMemoryBus ram_bus{memory, SharcPeripheralPhase::active};
    SharcStartup startup{memory, control, application};
    std::optional<DspCadence> cadence;
    std::optional<SharcWorker> worker;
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
  [[nodiscard]] bool access_device(MemoryAccess access, bool writing, std::uint32_t &value);
  [[nodiscard]] bool null_leaf_bus_cycle(MemoryAccess access, bool writing, std::uint32_t &value);
  void dispatch(BoardEvent event);
  void dispatch_due_events(std::uint64_t horizon);
  void dispatch_cs3(BoardEvent event);
  void dispatch_uart(BoardEvent event);
  void dispatch_uart_transmit(BoardEvent event);
  void schedule_uart_transmit(std::uint64_t cycles);
  void publish_uart_access(bool was_pending, bool was_transmitting);
  void dispatch_psc(BoardEvent event);
  void dispatch_psc1(BoardEvent event);
  void synchronize_pwm(std::uint64_t cycles);
  void dispatch_pru(BoardEvent event);
  void publish_pru_inputs(std::uint64_t timestamp, unsigned int source);
  void dispatch_sharc(BoardEvent event);
  void dispatch_sharc_serial(BoardEvent event);
  [[nodiscard]] std::uint64_t limit_on_next_peer(std::uint64_t before) const;
  [[nodiscard]] std::uint32_t quiet_serial_budget(BoardEvent event, std::uint64_t before) const;
  [[nodiscard]] std::optional<std::uint64_t> quiet_serial_deadline(BoardEvent event,
                                                                   std::uint64_t before);
  [[nodiscard]] bool advance_quiet_sharc_event(BoardEvent event, std::uint64_t horizon);
  [[nodiscard]] bool sharc_window_source(unsigned int source) const noexcept;
  [[nodiscard]] bool word_serial_fence(unsigned int source) const noexcept;
  [[nodiscard]] std::uint64_t word_serial_deadline();
  void materialize_word_serial_before(std::uint64_t before);
  void schedule_word_serial();
  [[nodiscard]] bool advance_quiet_sharc_serial(BoardEvent event, std::uint64_t before);
  [[nodiscard]] bool sharc_application_inputs_published(unsigned int transport) const;
  [[nodiscard]] std::uint32_t held_sharc_read_prefix(unsigned int transport,
                                                     std::uint64_t limit) const;

  struct SharcReadWait {
    BoardIdleAdvance advance;
    DspCadence cadence;
  };

  [[nodiscard]] std::optional<SharcReadWait> plan_held_sharc_read(BoardEvent event,
                                                                  std::uint64_t before) const;
  [[nodiscard]] bool advance_held_sharc_read(BoardEvent event, std::uint64_t before);

  [[nodiscard]] std::uint64_t limit_sharc_pair_on_calendar(std::uint64_t before) const;

  struct SharcPairWindow {
    std::uint64_t before;
    std::array<BoardIdleAdvance, 3> advances;
    std::array<DspCadence, 3> cadences;
    std::array<bool, 2> held_reads{};
  };

  [[nodiscard]] std::optional<SharcPairWindow> plan_sharc_application_pair(std::uint64_t before);
  [[nodiscard]] std::optional<SharcPairWindow>
  quiet_sharc_pair_schedule(std::uint64_t before) const;

  struct PendingSharcPair {
    SharcPairWindow window;
    std::array<std::optional<sharc::Snapshot>, 2> initial;
    std::array<SharcStartup::ApplicationProgress, 2> progress;
    std::array<Dsp::ApplicationGrant, 2> jobs{};
    std::array<bool, 2> running{};
  };

  [[nodiscard]] bool advance_sharc_application_pair(std::uint64_t horizon);
  void synchronize_sharc_access();
  void publish_mcasp_clock_for_access(std::uint32_t base);
  [[nodiscard]] std::uint64_t sharc_grant_access_cycle(std::uint64_t before) const;
  [[nodiscard]] bool stable_sharc_gpio_input(MemoryAccess access, std::uint64_t before) const;
  [[nodiscard]] std::optional<PendingSharcPair> speculate_sharc_pair(std::uint64_t before);
  [[nodiscard]] std::optional<PendingSharcPair> speculate_sharc_pair(SharcPairWindow window);
  [[nodiscard]] std::optional<SharcPairWindow>
  certify_arm_sharc_window(const SharcPairWindow &window) const;
  [[nodiscard]] PendingSharcPair snapshot_sharc_pair(SharcPairWindow window);
  void start_application_grants(PendingSharcPair &pair, const std::array<bool, 2> &selected);
  [[nodiscard]] std::exception_ptr
  finish_application_grants(PendingSharcPair &pair, std::exception_ptr fault = {}) noexcept;
  void finish_arm_sharc_window();
  void execute_application_grants(PendingSharcPair &pair, const std::array<bool, 2> &selected);
  [[nodiscard]] std::optional<std::array<bool, 2>> prepare_sharc_pair_retry(PendingSharcPair &pair,
                                                                            std::uint64_t before);
  void abort_sharc_owner(const PendingSharcPair &pair, std::size_t owner);
  [[nodiscard]] std::uint64_t sharc_pair_cut(const PendingSharcPair &pair) const;
  void stamp_sharc_pair(PendingSharcPair &pair) const;
  void publish_sharc_pair(const PendingSharcPair &pair);
  void abort_sharc_pair(const PendingSharcPair &pair);
  void settle_sharc_pair(std::optional<std::uint64_t> through);
  [[nodiscard]] std::uint32_t application_grant_prefix(unsigned int transport,
                                                       std::uint64_t limit) const;
  [[nodiscard]] SharcApplicationIo::SerialPeer serial_peer() noexcept;
  static std::optional<SharcApplicationIo::HeldSerialInput>
  held_serial_input(const void *owner, SharcSportLines lines, DacSerialPins pins) noexcept;
  void service_mcasp();
  static std::optional<bool> exchange_mcasp_serial(void *owner, SharcSportLines lines);
  static void sample_dac(void *owner, DacSerialPins pins, std::uint64_t timestamp) noexcept;
  static void
  observe_dac_word(void *owner, const SharcStereoWordEvent &word, std::uint64_t timestamp) noexcept;
  void publish_dac(const DacSerialFrame &frame, std::uint64_t timestamp) const noexcept;
  static void advance_mcasp_word_clock(void *owner, bool level, bool rising, bool frame_known);
  static std::optional<std::uint32_t> start_mcasp_word(void *owner, bool starts_frame, bool frame);
  static void finish_mcasp_word(void *owner, bool frame, std::optional<std::uint32_t> received);
  static bool mcasp_word_clock_quiet(const void *owner);
  static void transfer_mcasp_dma(void *owner, const EdmaFifoFrame &request);
  [[nodiscard]] std::span<std::byte>
  mcasp_dma_memory(std::uint32_t address, std::size_t bytes, bool writing) const;
  void complete_event(BoardEvent event, std::optional<std::uint64_t> following);
  void schedule_prus(std::uint64_t cycles);
  void schedule_i2c(std::uint64_t cycles, unsigned int source);
  void dispatch_i2c(BoardEvent event);
  void dispatch_eeprom_write(BoardEvent event);
  void acknowledge_i2c(const I2c &controller, std::uint32_t prior, bool vector_read);
  void schedule_usb(std::uint64_t cycles);
  void schedule_spi(std::uint64_t cycles);
  void publish_device_access(std::uint32_t base, bool writing);
  void publish_spi_events(DspBoundary boundary);
  [[nodiscard]] bool advance_spi_dma(unsigned int transport);
  [[nodiscard]] bool sharc_release_level(unsigned int transport) const;
  void publish_sharc_ready(unsigned int transport, bool ready);
  [[nodiscard]] std::optional<unsigned int> advance_spi();
  void pulse_timer(TimerMatches matches, unsigned int source12);
  static bool
  stable_arm_read(void *owner, armv5::StableWordRead request, std::uint32_t &value) noexcept;
  [[nodiscard]] bool event_faulted() const noexcept;
  [[nodiscard]] bool timer_clock_enabled() const noexcept;
  [[nodiscard]] std::optional<std::uint64_t> timer_match_deadline() const noexcept;
  void schedule_timer_match();
  void age_timers_through(std::uint64_t timestamp);
  void dispatch_timer_match(BoardEvent event);
  [[nodiscard]] std::uint64_t arm_access_cycle() const noexcept;
  void synchronize_time_access(std::uint32_t base);

  static constexpr std::uint32_t pll_base = 0x01c11000;
  static constexpr std::uint32_t edma_base = 0x01c00000;
  static constexpr std::uint32_t aintc_base = 0xfffee000;
  static constexpr std::uint32_t psc_base = 0x01c10000;
  static constexpr std::uint32_t syscfg_base = 0x01c14000;
  static constexpr std::uint32_t pruss_base = 0x01c34000;
  static constexpr std::uint32_t pruss_intc_bytes = 0x3000;
  static constexpr std::uint32_t pru0_data_base = 0x01c30000;
  static constexpr std::uint32_t pru1_data_base = 0x01c32000;
  static constexpr std::uint32_t pru0_control_base = 0x01c37000;
  static constexpr std::uint32_t pru1_control_base = 0x01c37800;
  static constexpr std::uint32_t pru0_instruction_base = 0x01c38000;
  static constexpr std::uint32_t pru1_instruction_base = 0x01c3c000;
  static constexpr std::uint32_t pru_data_bytes = 0x200;
  static constexpr std::uint32_t pru_instruction_bytes = 0x1000;
  static constexpr std::uint32_t timer0_base = 0x01c20000;
  static constexpr std::uint32_t timer1_base = 0x01c21000;
  static constexpr std::uint32_t spi0_base = 0x01c41000;
  static constexpr std::uint32_t mcasp1_base = 0x01d04000;
  static constexpr std::uint32_t uart1_base = 0x01d0c000;
  static constexpr std::uint32_t usb0_base = 0x01e00000;
  static constexpr std::uint32_t i2c0_base = 0x01c22000;
  static constexpr std::uint32_t i2c1_base = 0x01e28000;
  static constexpr std::uint32_t gpio_base = 0x01e26000;
  static constexpr std::uint32_t psc1_base = 0x01e27000;
  static constexpr std::uint32_t ehrpwm0_base = 0x01f00000;
  static constexpr std::uint32_t panel_base = 0x60000000;
  static constexpr std::uint32_t cs3_command_base = 0x62000000;
  static constexpr std::size_t device_count = 26;
  static constexpr unsigned int gpio_register_pins = 144;
  PllResetStatus pll_;
  Edma edma_;
  Aintc aintc_{Aintc::reset_reference()};
  Psc psc_{PscInstance::psc0, 0, {.spi = ModuleState::enabled}};
  Psc psc1_{PscInstance::psc1, std::nullopt, {.ehrpwm = ModuleState::enabled}};
  PrussIntc pruss_{ModuleState::reset_disabled};
  ContactScanPort contacts_;
  std::array<PruControl, 2> pru_controls_;
  PruRam pru0_data_{psc_, pru_data_bytes};
  PruRam pru1_data_{psc_, pru_data_bytes};
  PruRam pru0_instructions_{psc_, pru_instruction_bytes, pru_controls_.data()};
  PruRam pru1_instructions_{psc_, pru_instruction_bytes, &pru_controls_.back()};
  std::array<PruRuntime, 2> prus_{{PruRuntime({.control = pru_controls_.front(),
                                               .instruction = pru0_instructions_,
                                               .local = pru0_data_,
                                               .peer = pru1_data_,
                                               .interrupts = pruss_,
                                               .contacts = contacts_}),
                                   PruRuntime({.control = pru_controls_.back(),
                                               .instruction = pru1_instructions_,
                                               .local = pru1_data_,
                                               .peer = pru0_data_,
                                               .interrupts = pruss_,
                                               .contacts = contacts_})}};
  Timer64p timer0_;
  Timer64p timer1_;
  Gpio gpio_{Gpio::reset_reference(gpio_register_pins)};
  PanelScanPort panel_;
  // The observed firmware path accepts this provisional idle bus input.
  Cs3CommandPort cs3_command_{std::uint8_t{0}};
  Spi spi0_{{.chip_selects = 1, .previous_hold = false}};
  bool spi_character_started_{};
  bool spi_schedule_pending_{true};
  SpiNorLink spi_nor_;
  std::array<Dsp, 2> dsp_devices_;
  SpiSharcBus spi_bus_;
  bool dsp_reset_released_{};
  PanelAdc panel_adc_;
  I2c i2c0_{{.scl = true, .sda = true}, I2cMaster::scheduled};
  I2c i2c1_;
  std::optional<SerialEeprom> eeprom_;
  EepromInput::Publication eeprom_publication_;
  // The ARM0 handoff makes the configuration port accessible.
  Mcasp mcasp1_;
  std::span<const armv5::Memory::Region> mcasp_dma_ram_;
  bool mcasp_service_due_{};
  bool mcasp_irq_{};
  bool mcasp_rx_serviced_{};
  bool mcasp_tx_serviced_{};
  std::optional<SharcClockRatio> audio_clock_;
  std::optional<DspCadence> serial_cadence_;
  std::optional<std::uint64_t> word_serial_cursor_;
  PeriodicDispatches periodic_{};
  std::uint64_t paired_grants_{};
  std::uint64_t longest_native_grant_{};
  std::array<std::uint64_t, 2> paired_native_clocks_{};
  BoardTrace board_trace_{};
  bool group_sharc_application_{true};
  bool direct_serial_{};
  bool direct_dac_phase_{};
  unsigned int mcasp_frame_words_{};

  DacSerial dac_;
  void *dac_owner_{};
  DacSink dac_sink_{};
  // UART1 uses SYSCLK2, one input tick per two ARM base cycles.
  Uart uart1_{2};
  void *uart1_transmit_owner_{};
  Uart1TransmitSink uart1_transmit_sink_{};
  MidiSerial midi_input_;
  Syscfg syscfg_;
  Ehrpwm ehrpwm0_;
  std::uint64_t ehrpwm_clocks_{};
  Usb usb0_;
  std::array<Device, device_count> devices_{
      {{.base = pll_base, .size = 0x1000, .registers = &pll_},
       {.base = edma_base, .size = Edma::bytes, .registers = &edma_},
       {.base = aintc_base, .size = 0x2000, .registers = &aintc_, .yield_after_write = true},
       {.base = psc_base, .size = 0x1000, .registers = &psc_, .yield_after_write = true},
       {.base = psc1_base, .size = 0x1000, .registers = &psc1_, .yield_after_write = true},
       {.base = syscfg_base, .size = 0x1000, .registers = &syscfg_, .yield_after_write = true},
       {.base = ehrpwm0_base, .size = Ehrpwm::bytes, .registers = &ehrpwm0_},
       {.base = pruss_base,
        .size = pruss_intc_bytes,
        .registers = &pruss_,
        .yield_after_write = true},
       {.base = pru0_data_base, .size = pru_data_bytes, .registers = &pru0_data_},
       {.base = pru1_data_base, .size = pru_data_bytes, .registers = &pru1_data_},
       {.base = pru0_control_base,
        .size = 8,
        .registers = pru_controls_.data(),
        .yield_after_write = true},
       {.base = pru1_control_base,
        .size = 8,
        .registers = &pru_controls_.back(),
        .yield_after_write = true},
       {.base = pru0_instruction_base,
        .size = pru_instruction_bytes,
        .registers = &pru0_instructions_},
       {.base = pru1_instruction_base,
        .size = pru_instruction_bytes,
        .registers = &pru1_instructions_},
       {.base = timer0_base, .size = 0x1000, .registers = &timer0_, .yield_after_write = true},
       {.base = timer1_base, .size = 0x1000, .registers = &timer1_, .yield_after_write = true},
       {.base = spi0_base, .size = 0x1000, .registers = &spi0_, .yield_after_write = true},
       {.base = mcasp1_base, .size = Mcasp::bytes, .registers = &mcasp1_},
       {.base = uart1_base, .size = 0x1000, .registers = &uart1_},
       {.base = usb0_base, .size = 0x1000, .registers = &usb0_, .yield_after_write = true},
       {.base = i2c0_base,
        .size = 0x1000,
        .registers = &i2c0_,
        .yield_after_write = true,
        .i2c_controller = &i2c0_},
       {.base = i2c1_base,
        .size = 0x1000,
        .registers = &i2c1_,
        .yield_after_write = eeprom_.has_value(),
        .i2c_controller = eeprom_ ? &i2c1_ : nullptr},
       {.base = gpio_base, .size = 0x1000, .registers = &gpio_, .yield_after_write = true},
       {.base = panel_base, .size = 8, .registers = &panel_},
       {.base = ContactScanPort::base,
        .size = ContactScanPort::sample_bytes,
        .registers = &contacts_},
       {.base = cs3_command_base,
        .size = Cs3CommandPort::address_span,
        .registers = &cs3_command_,
        .yield_after_write = true}}};
  BoardScheduler scheduler_;
  const PanelStartupInput panel_input_;
  armv5::Core *mcu_{};
  std::array<sharc::Core, 2> *dsps_{};
  std::optional<McuIoFault> fault_;
  std::uint64_t completed_{};
  std::uint64_t arm_cycles_{};

  struct ArmGrant {
    std::uint64_t begin{};
    std::uint64_t end{};
    std::uint64_t bus_wait{};
  };

  ArmGrant arm_grant_{};
  std::optional<std::uint64_t> next_auxclk_;
  std::optional<std::uint64_t> quiet_sharc_cut_;
  std::optional<SharcPairWindow> arm_sharc_window_;
  std::optional<PendingSharcPair> pending_sharc_pair_;
  std::array<std::uint64_t, 2> paired_ram_packets_{};
  std::uint64_t sharc_arm_grants_{};
  std::uint64_t sharc_arm_accesses_{};
  std::uint64_t overlapping_arm_windows_{};
};

}
