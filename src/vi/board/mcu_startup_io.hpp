// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/contact_scan_port.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/midi_serial.hpp"
#include "vi/board/panel_adc.hpp"
#include "vi/board/panel_scan_port.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/board/spi_nor_link.hpp"
#include "vi/board/spi_sharc_bus.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/execution.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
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
#include <memory>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <string_view>
#include <vector>

namespace lead_a1 {

class SharcPlayback;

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
  using PcmSink = void (*)(void *, const PcmOutputFrame &) noexcept;
  using Uart1TransmitSink = void (*)(void *, const Uart::TransmittedByte &) noexcept;

  explicit McuStartupIo(PllResetCause cause,
                        PanelStartupInput panel = PanelStartupInput::reference,
                        StartupStorageInput storage = {});
  ~McuStartupIo();
  McuStartupIo(const McuStartupIo &) = delete;
  McuStartupIo &operator=(const McuStartupIo &) = delete;

  [[nodiscard]] armv5::Io callbacks();

  void bind_core(armv5::Core &mcu) noexcept { mcu_ = &mcu; }

  void bind_dsps(std::array<sharc::Core, 2> &dsps);
  void bind_pru_system_ram(PruSystemRam ram) noexcept;

  void sample_contact(std::uint8_t selector, std::optional<std::uint16_t> value) {
    contacts_.sample(selector, value);
  }

  void bind_mcasp_dma(std::span<const armv5::Memory::Region> ram) noexcept;
  void begin_playback(void *owner, PcmSink sink);
  void drain_sharc_owners() noexcept;
  [[nodiscard]] std::uint64_t direct_serial_words() const noexcept;
  [[nodiscard]] std::uint64_t longest_native_interval() const noexcept;

  void select_audio_clock(std::uint32_t sample_rate);
  void bind_board_trace(BoardTrace trace);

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

  void measure_sharc_waits() {
    for (auto &dsp : dsp_devices_) { dsp.measure_waits(); }
  }

  [[nodiscard]] auto sharc_waits() {
    return std::array{dsp_devices_.front().waits(), dsp_devices_.back().waits()};
  }

  struct SharcHandoffs {
    std::uint64_t bootstrap{};
    std::uint64_t deferred{};
    std::uint64_t link_intervals{};
    std::uint64_t local_dma{};
    std::uint64_t local_transmits{};
    std::uint64_t local_completions{};
    std::uint64_t direct_words{};
    std::uint64_t native{};
    std::uint64_t caller{};
    std::uint64_t caller_clocks{};
    std::uint64_t arm_continued{};
    std::uint64_t gpio_turns{};
    std::uint64_t gpio_batches{};
    std::uint64_t parked{};
    std::uint64_t empty{};
    std::uint64_t single{};
    std::uint64_t clocks{};
    std::uint64_t spi{};
  };

  [[nodiscard]] SharcHandoffs sharc_handoffs() const noexcept { return handoffs_; }

  struct GuestInstructions {
    std::uint64_t arm{};
    std::uint64_t dsp0{};
    std::uint64_t dsp1{};
    std::uint64_t dma_grants{};
  };

  // The host polls only after both playback owners have retired.
  [[nodiscard]] GuestInstructions playback_instructions() const;

  [[nodiscard]] std::uint64_t scheduled_dac_boundaries() const noexcept {
    return dsp_devices_.front().application().scheduled_dac_boundaries();
  }

  [[nodiscard]] std::uint64_t scheduled_sport_slots() const noexcept {
    return dsp_devices_.front().application().scheduled_sport_slots();
  }

  void queue_uart1_receive(MidiSerialTiming timing, std::span<const std::uint8_t> bytes);

  void bind_uart1_read(void *owner, Uart::ReceiveReadSink sink) noexcept {
    uart1_.bind_receive_read(owner, sink);
  }

  void bind_uart1_transmit(void *owner, Uart1TransmitSink sink) noexcept;
  void arm_boundary(std::uint64_t cycles);
  void publish_arm_interval(std::uint64_t core_start, std::uint64_t core_end) noexcept;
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
  friend class SharcPlayback;
  friend struct PairedArmIntervalFixture;
  friend struct SharcOwnerFixture;

  struct Device {
    std::uint32_t base;
    std::uint32_t size;
    MemoryDevice *registers;
    bool yield_after_write{};
    const I2c *i2c_controller{};
  };

  struct NativeWork {
    SharcExecution *dsp;
    unsigned int transport;
    std::uint64_t start;
    DspCadence cadence;
    bool arm_continued{};
    std::optional<bool> release{std::nullopt};
  };

  struct SharcPins {
    std::optional<bool> release;
    std::optional<bool> ready;
  };

  struct DmaTrace {
    BoardTrace sink{};
    std::uint64_t tick{};
    std::uint8_t transport{};
    BoardTraceKind kind{BoardTraceKind::boot_dma};
    [[nodiscard]] SharcMemoryBus::CompletionTrace completions() noexcept;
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
  [[nodiscard]] bool
  access_device(const Device &device, MemoryAccess access, bool writing, std::uint32_t &value);
  [[nodiscard]] bool
  access_local(Device device, MemoryAccess access, bool writing, std::uint32_t &value);
  [[nodiscard]] bool null_leaf_bus_cycle(MemoryAccess access, bool writing, std::uint32_t &value);
  void dispatch(BoardEvent event);
  [[nodiscard]] std::optional<DspBoundary> first_issue() const noexcept;
  [[nodiscard]] bool
  advance_dsps(std::uint64_t horizon, std::optional<BoardEvent> controller, bool overlap_arm);
  void service_buffered_word(std::uint64_t horizon);
  void start_private_dma(std::uint64_t horizon);
  void dispatch_due_events(std::uint64_t horizon, bool overlap_arm = false);
  void dispatch_playback(std::uint64_t horizon);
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
  void advance_bootstrap(DspBoundary boundary);
  [[nodiscard]] std::uint64_t project_boot_poll(DspBoundary boundary,
                                                const SharcExecution::Effect &effect);
  [[nodiscard]] bool boot_poll_input(BoardEvent event, unsigned transport) const;
  [[nodiscard]] bool resume_boot_polls(BoardEvent event);
  void resume_boot_poll(DspBoundary boundary, bool schedule);

  struct LinkInterval {
    std::uint64_t start{};
    std::uint64_t through{};
  };

  void publish_link_interval(LinkInterval window);
  [[nodiscard]] bool publish_dma_span(std::uint32_t clocks, std::uint64_t &timestamp);
  void service_word_fifo();
  [[nodiscard]] bool word_fifo_pending() const;
  [[nodiscard]] bool publish_word(std::uint64_t timestamp);
  void advance_link(LinkInterval window);
  [[nodiscard]] bool word_serial_fence(unsigned int source) const noexcept;
  [[nodiscard]] bool arm_owns_spi_event() const;
  void dispatch_arm_local(std::uint64_t horizon);
  [[nodiscard]] std::optional<std::uint64_t> arm_link_publication();
  [[nodiscard]] std::optional<std::uint64_t> arm_word_publication();
  [[nodiscard]] std::uint64_t word_serial_deadline();
  void materialize_word_serial_before(std::uint64_t before);
  void materialize_word_serial_at(BoardEvent event);
  void project_link();
  [[nodiscard]] bool admit_sharc_pin_change(unsigned int transport, std::uint64_t horizon);
  [[nodiscard]] std::optional<bool> pending_sharc_ready(unsigned int transport) const;
  [[nodiscard]] std::optional<bool> pending_sharc_release(unsigned int transport) const;
  [[nodiscard]] bool sharc_pins_admitted(unsigned int transport, SharcPins pins) const;
  [[nodiscard]] bool sharc_application_inputs_published(unsigned int transport) const;
  [[nodiscard]] std::uint64_t sharc_peer_deadline(std::uint64_t before,
                                                  bool private_execution = false,
                                                  std::optional<unsigned> receiver = {}) const;
  [[nodiscard]] SharcApplicationIo::OwnerSpans sharc_owner_spans(std::uint64_t before,
                                                                 std::uint64_t peer);
  [[nodiscard]] std::uint64_t sharc_input_deadline(std::uint64_t before) const;
  void close_absent_senders() noexcept;
  [[nodiscard]] bool run_sharc_owners(std::uint64_t horizon,
                                      bool overlap_arm = false,
                                      std::optional<unsigned> producer = {},
                                      SharcPins pins = {});
  void start_sharc_owner(NativeWork work,
                         const SharcExecution::Interval &interval,
                         SharcWordExchange *exchange,
                         std::optional<bool> ready);
  [[nodiscard]] bool sharc_owners_running() const noexcept;
  [[nodiscard]] bool finish_sharc_owners();
  void flush_sharc_waits(std::uint64_t through);
  void synchronize_arm_access(std::uint32_t base);
  void publish_mcasp_clock_for_access(std::uint32_t base);
  [[nodiscard]] std::uint64_t arm_io_issue_cycle(std::uint64_t before) const;
  [[nodiscard]] std::optional<std::uint32_t>
  stable_controller_status(MemoryAccess access) const noexcept;
  [[nodiscard]] SharcApplicationIo::WordPeer serial_peer() noexcept;
  void service_mcasp();
  static void
  observe_dac_word(void *owner, const SharcStereoWordEvent &word, std::uint64_t timestamp) noexcept;
  void publish_pcm(const PcmOutputFrame &frame, std::uint64_t timestamp) const noexcept;
  static void advance_mcasp_word_clock(void *owner, bool level, bool rising, bool frame_known);
  static std::optional<std::uint32_t> start_mcasp_word(void *owner, bool starts_frame, bool frame);
  static void finish_mcasp_word(void *owner, bool frame, std::optional<std::uint32_t> received);
  static bool mcasp_word_clock_quiet(const void *owner);
  static bool mcasp_waiting_for_rise(const void *owner);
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
  void publish_sharc_ready(DspBoundary boundary, bool ready);
  void trace_sharc_release(DspBoundary boundary, std::optional<bool> released) const noexcept;
  [[nodiscard]] std::optional<unsigned int> advance_spi();
  void pulse_timer(TimerMatches matches, unsigned int source12);
  static armv5::WaitingPrefix poll_gpio(void *owner, armv5::BitPoll request) noexcept;
  [[nodiscard]] armv5::WaitingPrefix poll_ready(armv5::BitPoll request);
  template <unsigned int width>
  static bool
  stable_arm_read(void *owner, armv5::StableRead request, std::uint32_t &value) noexcept;
  [[nodiscard]] bool event_faulted() const noexcept;
  [[nodiscard]] bool timer_clock_enabled() const noexcept;
  [[nodiscard]] std::optional<std::uint64_t> timer_match_deadline() const noexcept;
  void schedule_timer_match();
  void age_timers_through(std::uint64_t timestamp);
  void dispatch_timer_match(BoardEvent event);
  [[nodiscard]] std::uint64_t arm_access_cycle() const noexcept;
  void synchronize_time_access(std::uint32_t base, bool writing);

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
  enum class SpiUpdate : std::uint8_t { none, controller, routing };
  SpiUpdate spi_update_{SpiUpdate::routing};
  SpiNorLink spi_nor_;
  SharcWordExchange exchange_;
  std::array<SharcExecution, 2> dsp_devices_;
  std::array<std::optional<NativeWork>, 2> running_sharc_;

  struct BootPoll {
    std::uint64_t next_issue;
    std::uint64_t deadline;
  };

  // Local issue times. A sleeping processor has no cursor until an input wakes it.
  std::array<std::optional<std::uint64_t>, 2> dsp_issue_;
  std::array<std::optional<BootPoll>, 2> boot_polls_;
  std::array<DmaTrace, 2> dsp_dma_trace_;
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
  std::optional<std::uint64_t> link_deadline_;

  struct ArmWordLimit {
    std::uint64_t cursor;
    unsigned private_words;
    std::uint64_t before;
  };

  std::optional<ArmWordLimit> arm_word_limit_;

  PeriodicDispatches periodic_{};
  SharcHandoffs handoffs_{};
  std::uint64_t longest_native_interval_{};
  BoardTrace board_trace_{};
  bool pcm_phase_known_{};
  unsigned int mcasp_frame_words_{};

  PcmFrameAssembler pcm_output_;
  void *pcm_owner_{};
  PcmSink pcm_sink_{};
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

  struct ArmInterval {
    std::uint64_t begin{};
    std::uint64_t end{};
    std::uint64_t bus_wait{};
  };

  ArmInterval arm_interval_{};
  std::optional<std::uint64_t> next_auxclk_;
  std::optional<std::uint64_t> arm_io_deadline_;
  std::unique_ptr<SharcPlayback> playback_;
};

}
