// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"

#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/board/midi_serial.hpp"
#include "vi/board/panel_adc.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/board/spi_sharc_bus.hpp"
#include "vi/board/spi_sharc_link.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/sharc_startup.hpp"
#include "vi/mcu/edma.hpp"
#include "vi/mcu/i2c.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/mcu/timer64p.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::size_t os_bundle_flash_address = 0x080000;

constexpr unsigned int psc_event = 0;
constexpr unsigned int timer_match_event = 1;
constexpr unsigned int spi_event = 2;
constexpr unsigned int usb_reset_event = 3;
constexpr unsigned int usb_phy_lock_event = 4;
constexpr unsigned int first_spi_dma_event = 5;
constexpr unsigned int first_sharc_event = 7;
constexpr unsigned int sharc_serial_event = 9;
constexpr std::array sharc_pair_sources{
    first_sharc_event, first_sharc_event + 1, sharc_serial_event};

bool sharc_core_source(unsigned int source) {
  return source >= first_sharc_event && source < sharc_serial_event;
}

constexpr auto future_sharc_counter_limit = std::numeric_limits<std::uint64_t>::max() - 256;
constexpr unsigned int first_pru_event = 10;
constexpr unsigned int midi_receive_event = 12;

bool pru_source(unsigned int source) {
  return source >= first_pru_event && source < midi_receive_event;
}

constexpr unsigned int i2c0_event = 13;
constexpr unsigned int i2c1_event = 14;
constexpr unsigned int cs3_event = 15;
constexpr unsigned int psc1_event = 16;
constexpr unsigned int uart_transmit_event = 17;
constexpr unsigned int eeprom_write_event = 18;
// Candidate EMIFA timing: four asynchronous clocks per byte at SYSCLK4.
constexpr std::uint64_t cs3_strobe_cycles = 16;
constexpr unsigned int i2c0_interrupt = 15;
constexpr unsigned int i2c1_interrupt = 51;
constexpr unsigned int uart1_receive_source = 53;
constexpr std::uint64_t auxclk_period = 19;

// Advance from an AUXCLK edge while preserving the original absolute phase.
std::optional<std::uint64_t> auxclk_after(std::uint64_t timestamp) {
  constexpr auto limit = std::numeric_limits<std::uint64_t>::max();
  if (timestamp > limit - auxclk_period) { return {}; }
  return timestamp + auxclk_period;
}

constexpr std::uint64_t sysclk4_period = 4;
// The candidate EEPROM programs a page in one millisecond of the ARM clock.
constexpr std::uint64_t serial_eeprom_write_cycles = arm_reference_hz / 1'000;
// The VM supplies bounded USB startup timing while the virtual cable is absent.
constexpr std::uint64_t usb_reset_cycles = 16;
constexpr std::uint64_t usb_phy_lock_cycles = 4 * auxclk_period;
// One VM-supplied DSP peripheral clock per IOD0 word grant.
constexpr std::uint64_t spi_dma_period = 3;
constexpr unsigned int timer0_source12 = 21;
constexpr unsigned int timer0_pruss_event12 = 3;
constexpr unsigned int timer1_source12 = 23;
constexpr unsigned int model_gpio_bank = 4;
constexpr unsigned int dsp_handshake_bank = 3;
constexpr std::uint32_t flag0_sample = 1U;
constexpr std::uint32_t flag1_high = 1U << 2;
constexpr std::uint32_t flag1_output = 1U << 3;
constexpr std::uint16_t model_gpio_inputs = 0x0040;
constexpr std::uint16_t all_gpio_inputs = 0xffff;
constexpr std::uint8_t model_panel_selector = 1;
constexpr std::uint8_t model_panel_inputs = 0x3f;
constexpr std::uint8_t alternate_panel_inputs = 0x40;
constexpr std::array<std::uint8_t, 4> alternate_panel_rows{2, 4, 8, 16};
constexpr std::array<std::uint8_t, 9> contact_selectors{0, 1, 2, 4, 8, 16, 32, 64, 128};
constexpr std::uint32_t panel_reference_mv = 2'500;
// The VM supplies a centered analog profile until the panel is measured.
constexpr auto panel_input_mv = [] {
  PanelAdc::Inputs inputs{};
  inputs.fill(panel_reference_mv / 2);
  return inputs;
}();
constexpr std::array flash_id{std::byte{0x20}, std::byte{0xba}, std::byte{0x16}};
constexpr unsigned int dsp_reset_bank = 4;
constexpr std::uint16_t dsp_reset_signal = 0x2000;
constexpr SpiSharcWiring transport0_select{.bank = 2,
                                           .select_pin = 11,
                                           .clock_pin = 9,
                                           .mosi_pin = 10,
                                           .active_low = true,
                                           .clock_pull = true,
                                           .select_pull = true};
constexpr SpiSharcWiring transport1_select{.bank = 2,
                                           .select_pin = 12,
                                           .clock_pin = 9,
                                           .mosi_pin = 10,
                                           .active_low = true,
                                           .clock_pull = true,
                                           .select_pull = true};

BoardScheduleState startup_schedule() {
  auto sources = std::vector<BoardSource>(eeprom_write_event + 1, {.priority = 1});
  // The page is ready if an I2C address byte completes on the same clock.
  sources[eeprom_write_event].priority = 0;
  return {.sources = std::move(sources)};
}

std::optional<SerialEeprom> prepare_eeprom(std::span<const std::byte> image) {
  if (image.empty()) { return {}; }
  if (image.size() != SerialEeprom::size) {
    throw std::invalid_argument("The virtual EEPROM image must contain 256 KiB");
  }
  return SerialEeprom(std::span<const std::byte, SerialEeprom::size>(image),
                      serial_eeprom_write_cycles);
}

}

McuStartupIo::Dsp::Dsp() {
  memory.map_2148x_5mbit_ram();
  memory.map_io({.first_word = sharc_sysctl_word, .words = 1}, control);
}

McuStartupIo::McuStartupIo(PllResetCause cause,
                           PanelStartupInput panel,
                           StartupStorageInput storage)
    : spi_nor_(spi0_, storage.firmware_bundle, true, flash_id, os_bundle_flash_address),
      spi_bus_(spi0_,
               gpio_,
               std::array{SpiSharcEndpoint{.receiver = &dsp_devices_[0].spi,
                                           .memory = &dsp_devices_[0].memory,
                                           .wiring = transport0_select,
                                           .held_in_reset = true},
                          SpiSharcEndpoint{.receiver = &dsp_devices_[1].spi,
                                           .memory = &dsp_devices_[1].memory,
                                           .wiring = transport1_select,
                                           .held_in_reset = true}},
               &spi_nor_),
      panel_adc_(panel_reference_mv, panel_input_mv),
      i2c1_({.scl = true, .sda = true},
            storage.eeprom.bytes.empty() ? I2cMaster::unbound : I2cMaster::scheduled),
      eeprom_(prepare_eeprom(storage.eeprom.bytes)),
      eeprom_publication_(storage.eeprom.publication),
      scheduler_(startup_schedule()),
      panel_input_(panel) {
  if (!eeprom_ && eeprom_publication_.write != nullptr) {
    throw std::invalid_argument("EEPROM publication requires backing bytes");
  }
  pll_.latch(cause);
  const bool contact_scan = panel == PanelStartupInput::a1r_contact_scan;
  const std::uint16_t gpio_inputs = contact_scan ? 0 : model_gpio_inputs;
  gpio_.sample(model_gpio_bank, {.value = gpio_inputs, .known = all_gpio_inputs});
  const bool alternate = panel != PanelStartupInput::reference;
  panel_.sample(model_panel_selector, alternate ? alternate_panel_inputs : model_panel_inputs);
  if (alternate) {
    for (const auto selector : alternate_panel_rows) { panel_.sample(selector, 0); }
  }
  // These raw contact levels are a VM input hypothesis.
  if (contact_scan) {
    for (const auto selector : contact_selectors) { contacts_.sample(selector, 0); }
  }
}

armv5::Io McuStartupIo::callbacks() {
  return {.owner = this,
          .read = read,
          .write = write,
          .swap = swap,
          .read_stable_word = stable_arm_read};
}

void McuStartupIo::bind_dsps(std::array<sharc::Core, 2> &dsps) {
  for (auto &dsp : dsp_devices_) {
    if (!dsp.worker) { dsp.worker.emplace(); }
  }
  dsps_ = &dsps;
  // The VM supplies low levels for undriven handshake inputs during boot.
  gpio_.sample(dsp_handshake_bank, {.value = 0, .known = all_gpio_inputs});
}

void McuStartupIo::bind_pru_system_ram(PruSystemRam ram) noexcept {
  for (auto &pru : prus_) { pru.bind_system_ram(ram); }
}

void McuStartupIo::bind_mcasp_dma(std::span<const armv5::Memory::Region> ram) noexcept {
  mcasp_dma_ram_ = ram;
}

void McuStartupIo::bind_dac(void *owner, DacSink sink) noexcept {
  dac_ = {};
  direct_dac_phase_ = false;
  if (direct_serial_ && sink != nullptr) {
    if (const auto phase = dsp_devices_.front().application.dac_partial_phase()) {
      dac_.synchronize_half(*phase);
      direct_dac_phase_ = true;
    }
  }
  dac_owner_ = owner;
  dac_sink_ = sink;
}

std::uint64_t McuStartupIo::sharc_reference_serial_dispatches() const noexcept {
  return dsp_devices_.front().application.reference_serial_dispatches();
}

std::uint64_t McuStartupIo::direct_serial_words() const noexcept {
  return direct_serial_ ? scheduled_sport_slots() : 0;
}

std::uint64_t McuStartupIo::longest_paired_native_grant() const noexcept {
  return longest_native_grant_;
}

void McuStartupIo::select_audio_clock(std::uint32_t sample_rate) {
  if (arm_cycles_ != 0 || audio_clock_) {
    throw std::logic_error("Select the audio clock before board execution");
  }
  audio_clock_ = application_clock(sample_rate);
}

SharcMemoryBus::CompletionTrace McuStartupIo::Dsp::DmaTrace::completions() noexcept {
  if (sink.observe == nullptr) { return {}; }
  return {.owner = this,
          .observe = [](void *owner,
                        SharcMemoryMaster master,
                        const SharcMemoryRequest &request,
                        std::uint64_t value) noexcept {
            const auto &trace = *static_cast<const DmaTrace *>(owner);
            constexpr unsigned int access_bits = 2;
            const auto phase = (static_cast<unsigned int>(master) << access_bits) |
                               static_cast<unsigned int>(request.kind);
            trace.sink.emit({.tick = trace.tick,
                             .value = value,
                             .address = request.access.address,
                             .kind = trace.kind,
                             .transport = trace.transport,
                             .width = static_cast<std::uint8_t>(request.access.width),
                             .phase = static_cast<std::uint8_t>(phase)});
          }};
}

void McuStartupIo::select_sharc_execution(bool group_application,
                                          BoardTrace trace,
                                          bool direct_serial) {
  if (arm_cycles_ != 0 || scheduler_.state().active) {
    throw std::logic_error("Select SHARC execution and tracing before board execution");
  }
  group_sharc_application_ = group_application;
  direct_serial_ = direct_serial;
  board_trace_ = trace;
  for (std::size_t index = 0; index < dsp_devices_.size(); ++index) {
    auto &dsp = dsp_devices_[index];
    dsp.dma_trace = {.sink = trace, .transport = static_cast<std::uint8_t>(index)};
    dsp.ram_bus.trace_completions(dsp.dma_trace.completions());
  }
}

std::optional<std::uint64_t> McuStartupIo::next_event_cycle() const {
  const auto event = scheduler_.next();
  return event ? std::optional{event->timestamp} : std::nullopt;
}

bool McuStartupIo::sharc_window_source(unsigned int source) const noexcept {
  return sharc_core_source(source) || (source == sharc_serial_event && !word_serial_cursor_);
}

bool McuStartupIo::word_serial_fence(unsigned int source) const noexcept {
  // CS3 publishes directly into the SHARC PDAP queue serviced by serial DMA.
  return word_serial_cursor_ &&
         (source == psc_event || source == spi_event || source == cs3_event ||
          (source >= first_spi_dma_event && source <= sharc_serial_event));
}

std::optional<std::uint64_t> McuStartupIo::next_arm_event_cycle() {
  settle_sharc_pair({});
  quiet_sharc_cut_.reset();
  const auto event = scheduler_.next();
  if (!event) { return {}; }
  const auto first = event->timestamp;
  constexpr std::uint64_t sharc_lookahead = 64;
  if (!group_sharc_application_ || !sharc_window_source(event->source) ||
      first >= future_sharc_counter_limit - sharc_lookahead) {
    return first;
  }
  const auto lookahead = first + sharc_lookahead;
  if (mcu_ != nullptr) {
    if (const auto plan = plan_sharc_application_pair(lookahead)) {
      arm_sharc_window_ = certify_arm_sharc_window(*plan);
      if (!arm_sharc_window_) { pending_sharc_pair_ = speculate_sharc_pair(*plan); }
    }
    if (arm_sharc_window_ || pending_sharc_pair_) {
      const auto before =
          arm_sharc_window_ ? arm_sharc_window_->before : pending_sharc_pair_->window.before;
      quiet_sharc_cut_ = before;
      if (std::has_single_bit(++sharc_arm_grants_)) {
        std::clog << "ARM SHARC-bounded grants " << sharc_arm_grants_ << " at board clock " << first
                  << ", before " << before << '\n';
      }
      return before;
    }
  }
  if (event->source == sharc_serial_event) {
    quiet_sharc_cut_ = quiet_serial_deadline(*event, lookahead);
  } else {
    const auto before = limit_on_next_peer(lookahead);
    if (const auto wait = plan_held_sharc_read(*event, before)) {
      quiet_sharc_cut_ = std::min(before, wait->advance.next);
    }
  }
  return quiet_sharc_cut_.value_or(first);
}

void McuStartupIo::queue_uart1_receive(MidiSerialTiming timing,
                                       std::span<const std::uint8_t> bytes) {
  if (scheduler_.state().active || timing.start < arm_cycles_) {
    throw std::invalid_argument("UART input requires an idle, nonpast board boundary");
  }
  settle_sharc_pair({});
  const bool already_queued = midi_input_.next().has_value();
  midi_input_.enqueue(timing, bytes);
  arm_grant_ = {};
  quiet_sharc_cut_.reset();
  if (const auto next = midi_input_.next(); next && !already_queued) {
    scheduler_.rearm(midi_receive_event, next->completed_at);
  }
}

void McuStartupIo::bind_uart1_transmit(void *owner, Uart1TransmitSink sink) noexcept {
  uart1_transmit_owner_ = owner;
  uart1_transmit_sink_ = sink;
}

void McuStartupIo::arm_boundary(std::uint64_t cycles) {
  settle_sharc_pair(cycles);
  quiet_sharc_cut_.reset();
  arm_grant_ = {};
  arm_cycles_ = std::max(arm_cycles_, cycles);
  if (!scheduler_.state().sources[psc_event].next && psc_.transitioning()) {
    // The VM startup profile uses a one-base-cycle PSC delay after retirement
    // of the command write. Deliver completion at the next ARM boundary.
    scheduler_.rearm(psc_event, cycles + 1);
  }
  if (!scheduler_.state().sources[psc1_event].next && psc1_.transitioning()) {
    scheduler_.rearm(psc1_event, cycles + 1);
  }
  if (!next_auxclk_ && timer_clock_enabled()) {
    next_auxclk_ = auxclk_after(cycles - (cycles % auxclk_period));
    schedule_timer_match();
  }
  if (spi_schedule_pending_) { schedule_spi(cycles); }
  if (event_faulted()) { return; }
  schedule_usb(cycles);
  schedule_prus(cycles);
  schedule_uart_transmit(cycles);
  schedule_i2c(cycles, i2c0_event);
  if (eeprom_) { schedule_i2c(cycles, i2c1_event); }
  if (cs3_command_.remaining_bytes() != 0 && !scheduler_.state().sources[cs3_event].next) {
    scheduler_.rearm(cs3_event, cycles + cs3_strobe_cycles);
  }
  dispatch_due_events(cycles);
}

void McuStartupIo::dispatch_due_events(std::uint64_t horizon) {
  while (!event_faulted()) {
    const auto next = scheduler_.next();
    if (!next || next->timestamp > horizon) { return; }
    if (group_sharc_application_ && sharc_window_source(next->source) &&
        (advance_sharc_application_pair(horizon) || advance_quiet_sharc_event(*next, horizon))) {
      continue;
    }
    const bool word_visibility = word_serial_fence(next->source);
    if (word_visibility) {
      const auto &sources = scheduler_.state().sources;
      const auto priority = sources[next->source].priority;
      const auto serial_priority = sources[sharc_serial_event].priority;
      const bool serial_precedes =
          priority > serial_priority ||
          (priority == serial_priority && next->source > sharc_serial_event);
      const auto include_time =
          serial_precedes && next->timestamp < std::numeric_limits<std::uint64_t>::max();
      materialize_word_serial_before(next->timestamp + static_cast<unsigned int>(include_time));
    }
    const auto pending = scheduler_.claim();
    if (!pending) { throw std::logic_error("Board event disappeared"); }
    dispatch(pending->event);
    if (!event_faulted() && word_visibility && next->source != sharc_serial_event) {
      schedule_word_serial();
    }
  }
}

std::optional<std::uint64_t> McuStartupIo::cs3_write_completion() const {
  const auto first = scheduler_.state().sources[cs3_event].next;
  const auto bytes = cs3_command_.remaining_bytes();
  if (!first || bytes == 0) { return {}; }
  return *first + ((bytes - 1) * cs3_strobe_cycles);
}

std::span<const std::byte> McuStartupIo::eeprom_image() const noexcept {
  return eeprom_ ? eeprom_->image() : std::span<const std::byte>{};
}

void McuStartupIo::dispatch(BoardEvent event) {
  switch (event.source) {
    case psc_event: dispatch_psc(event); return;
    case psc1_event: dispatch_psc1(event); return;
    case midi_receive_event: dispatch_uart(event); return;
    case uart_transmit_event: dispatch_uart_transmit(event); return;
    case i2c0_event:
    case i2c1_event: dispatch_i2c(event); return;
    case cs3_event: dispatch_cs3(event); return;
    case eeprom_write_event: dispatch_eeprom_write(event); return;
    default: break;
  }

  std::optional<std::uint64_t> following;
  if (event.source == spi_event) {
    if (const auto delay = advance_spi()) { following = event.timestamp + *delay; }
    if (event_faulted()) { return; }
  } else if (event.source == usb_reset_event) {
    usb0_.complete_reset();
  } else if (event.source == usb_phy_lock_event) {
    syscfg_.complete_usb_phy_lock();
  } else if (pru_source(event.source)) {
    dispatch_pru(event);
    return;
  } else if (event.source == sharc_serial_event) {
    dispatch_sharc_serial(event);
    return;
  } else if (event.source >= first_sharc_event) {
    dispatch_sharc(event);
    return;
  } else if (event.source >= first_spi_dma_event) {
    const auto transport = event.source - first_spi_dma_event;
    dsp_devices_[transport].dma_trace.tick = event.timestamp;
    if (advance_spi_dma(transport)) { following = event.timestamp + spi_dma_period; }
    if (event_faulted()) { return; }
  } else if (event.source == timer_match_event) {
    dispatch_timer_match(event);
    return;
  } else {
    throw std::logic_error("Unknown board event source");
  }
  complete_event(event, following);
}

void McuStartupIo::dispatch_cs3(BoardEvent event) {
  const auto strobe = cs3_command_.next_strobe();
  const auto offset = strobe ? Cs3CommandPort::port_stride * strobe->transport : 0U;
  try {
    if (!strobe) { throw std::logic_error("CS3 event has no posted byte"); }
    auto &application = dsp_devices_.at(strobe->transport).application;
    if (!application.has_serial_dma()) {
      throw std::runtime_error("CS3 transfer precedes startup of the SHARC application DMA");
    }
    application.receive_cs3_byte(strobe->value);
    cs3_command_.complete_byte();
    const auto next = cs3_command_.remaining_bytes() != 0
                          ? std::optional{event.timestamp + cs3_strobe_cycles}
                          : std::nullopt;
    complete_event(event, next);
  } catch (...) {
    fault_ = McuIoFault{.operation = "EMIFA CS3 strobe",
                        .access = {.address = cs3_command_base + offset, .size = 0},
                        .cause = std::current_exception()};
  }
}

void McuStartupIo::schedule_i2c(std::uint64_t cycles, unsigned int source) {
  const bool storage = source == i2c1_event;
  const auto &controller = storage ? i2c1_ : i2c0_;
  const auto next = controller.transfer();
  if (scheduler_.state().sources[source].next) {
    if (!next) { scheduler_.park(source); }
  } else if (next) {
    const auto period = storage ? sysclk4_period : auxclk_period;
    scheduler_.rearm(source, cycles + (next->module_cycles * period));
  }
}

void McuStartupIo::dispatch_i2c(BoardEvent event) {
  const bool storage = event.source == i2c1_event;
  auto &controller = storage ? i2c1_ : i2c0_;
  try {
    const auto request = controller.transfer();
    if (!request) { throw std::logic_error("I2C clock event without a transfer"); }
    const auto before = controller.pending_interrupts();
    I2cResponse response;
    if (storage) {
      if (!eeprom_) { throw std::logic_error("I2C1 transfer without a virtual EEPROM"); }
      response = eeprom_->respond(*request, event.timestamp);
    } else {
      response = panel_adc_.respond(*request);
    }
    controller.complete_transfer(response);
    if ((controller.pending_interrupts() & ~before) != 0) {
      aintc_.pulse(storage ? i2c1_interrupt : i2c0_interrupt);
    }
    std::optional<std::uint64_t> following;
    if (const auto next = controller.transfer()) {
      const auto period = storage ? sysclk4_period : auxclk_period;
      following = event.timestamp + (next->module_cycles * period);
    }
    complete_event(event, following);
    if (storage && request->phase == I2cPhase::stop &&
        !scheduler_.state().sources[eeprom_write_event].next) {
      if (const auto deadline = eeprom_->write_completion()) {
        scheduler_.rearm(eeprom_write_event, *deadline);
      }
    }
  } catch (...) {
    fault_ = McuIoFault{.operation = storage ? "I2C1 clock event" : "I2C0 clock event",
                        .access = {.address = storage ? i2c1_base : i2c0_base, .size = 0},
                        .cause = std::current_exception()};
  }
}

void McuStartupIo::dispatch_eeprom_write(BoardEvent event) try {
  if (!eeprom_) { throw std::logic_error("Write completion without a virtual EEPROM"); }
  eeprom_->complete_write(event.timestamp);
  complete_event(event, std::nullopt);
  if (eeprom_publication_.write != nullptr) {
    eeprom_publication_.write(eeprom_publication_.owner, eeprom_->image());
  }
} catch (...) {

  fault_ = McuIoFault{.operation = "I2C1 EEPROM page completion",
                      .access = {.address = i2c1_base, .size = 0},
                      .cause = std::current_exception()};
}

void McuStartupIo::acknowledge_i2c(const I2c &controller, std::uint32_t prior, bool vector_read) {
  const auto pending = controller.pending_interrupts();
  if (pending != 0 && (((pending & ~prior) != 0) || vector_read)) {
    aintc_.pulse(&controller == &i2c0_ ? i2c0_interrupt : i2c1_interrupt);
    if (mcu_ != nullptr) { mcu_->request_yield(); }
  }
}

void McuStartupIo::dispatch_uart(BoardEvent event) {
  const auto arrived = midi_input_.next();
  if (!arrived || arrived->completed_at != event.timestamp) {
    throw std::logic_error("UART receive does not match its wire deadline");
  }
  const bool was_pending = uart1_.receive_interrupt();
  const auto received = uart1_.receive(arrived->value);
  board_trace_.emit({.tick = event.timestamp,
                     .value = arrived->value,
                     .address = 0,
                     .kind = BoardTraceKind::uart_receive,
                     .phase = static_cast<std::uint8_t>(received)});
  midi_input_.retire(event.timestamp);
  if (!was_pending && uart1_.receive_interrupt()) { aintc_.pulse(uart1_receive_source); }
  const auto next = midi_input_.next();
  complete_event(event, next ? std::optional{next->completed_at} : std::nullopt);
}

void McuStartupIo::schedule_uart_transmit(std::uint64_t cycles) {
  const auto scheduled = scheduler_.state().sources[uart_transmit_event].next;
  if (scheduled) {
    if (!uart1_.transmit_active()) { scheduler_.park(uart_transmit_event); }
  } else if (uart1_.transmit_active()) {
    const auto deadline = uart1_.schedule_transmit(cycles);
    if (!deadline) { throw std::logic_error("Pending UART transmit has no deadline"); }
    scheduler_.rearm(uart_transmit_event, *deadline);
  }
}

void McuStartupIo::dispatch_uart_transmit(BoardEvent event) {
  const auto byte = uart1_.complete_transmit(event.timestamp);
  complete_event(event, uart1_.schedule_transmit(event.timestamp));
  if (uart1_transmit_sink_ != nullptr) { uart1_transmit_sink_(uart1_transmit_owner_, byte); }
}

void McuStartupIo::publish_uart_access(bool was_pending, bool was_transmitting) {
  const bool interrupt = !was_pending && uart1_.receive_interrupt();
  if (interrupt) { aintc_.pulse(uart1_receive_source); }
  if (mcu_ != nullptr && (interrupt || was_transmitting != uart1_.transmit_active())) {
    mcu_->request_yield();
  }
}

void McuStartupIo::dispatch_psc(BoardEvent event) {
  const auto previous = psc_.pru_state();
  psc_.complete_transition();
  const auto pru = psc_.pru_state();
  if (!pru) { throw std::logic_error("PSC0 lacks its PRU module"); }
  if (pru != previous) {
    for (auto &runtime : prus_) {
      runtime.settle_poll(event.timestamp - 1);
      runtime.cancel_poll();
    }
  }
  pruss_.set_module_state(*pru);
  for (auto &control : pru_controls_) { control.set_module_state(*pru); }
  if (*pru == ModuleState::sync_reset || *pru == ModuleState::reset_disabled) {
    for (auto &runtime : prus_) { runtime.reset(); }
  }
  const auto spi = psc_.spi_state();
  spi0_.set_module_power(
      {.clock_enabled = spi == ModuleState::enabled || spi == ModuleState::sync_reset,
       .reset_asserted = spi == ModuleState::reset_disabled || spi == ModuleState::sync_reset});
  complete_event(event, std::nullopt);
  schedule_prus(event.timestamp);
}

void McuStartupIo::dispatch_psc1(BoardEvent event) {
  synchronize_pwm(event.timestamp);
  psc1_.complete_transition();
  const auto pwm = psc1_.ehrpwm_state();
  if (pwm == ModuleState::reset_disabled || pwm == ModuleState::sync_reset) { ehrpwm0_.reset(); }
  complete_event(event, std::nullopt);
}

void McuStartupIo::synchronize_pwm(std::uint64_t cycles) {
  // SYSCLK2 is the eHRPWM module input at one clock per two ARM base cycles.
  const auto clocks = cycles / 2;
  if (clocks < ehrpwm_clocks_) { throw std::logic_error("eHRPWM time went backwards"); }
  if (syscfg_.pwm_timebase_enabled() && psc1_.ehrpwm_state() == ModuleState::enabled) {
    ehrpwm0_.advance(clocks - ehrpwm_clocks_);
  }
  ehrpwm_clocks_ = clocks;
}

void McuStartupIo::dispatch_pru(BoardEvent event) {
  ++periodic_.pru;
  const auto index = event.source - first_pru_event;
  auto &pru = prus_.at(index);
  try {
    pru.tick();
  } catch (...) {
    constexpr std::array instruction_bases{pru0_instruction_base, pru1_instruction_base};
    fault_ = McuIoFault{.operation = "PRU clock event",
                        .access = {.address = instruction_bases.at(index), .size = 0},
                        .cause = std::current_exception()};
    return;
  }
  std::optional<std::uint64_t> following;
  const auto first = event.timestamp + 1;
  if (pru.needs_clock() && !pru.park_poll(first)) { following = first; }
  complete_event(event, following);
  publish_pru_inputs(event.timestamp, event.source);
}

void McuStartupIo::publish_pru_inputs(std::uint64_t timestamp, unsigned int source) {
  for (unsigned int index = 0; index < prus_.size(); ++index) {
    const auto target = first_pru_event + index;
    // A lower-numbered PRU samples its old input if it precedes the producer.
    const auto through = target <= source || timestamp == 0 ? timestamp : timestamp - 1;
    if (const auto next = prus_[index].wake_poll(through)) { scheduler_.rearm(target, *next); }
  }
}

void McuStartupIo::schedule_prus(std::uint64_t cycles) {
  for (unsigned int index = 0; index < prus_.size(); ++index) {
    const auto source = first_pru_event + index;
    const bool scheduled = scheduler_.state().sources[source].next.has_value();
    if (prus_[index].needs_clock() && !prus_[index].parked()) {
      // The VM advances PRU instruction boundaries in ARM base cycles.
      if (!scheduled) { scheduler_.rearm(source, cycles + 1); }
    } else if (scheduled) {
      scheduler_.park(source);
    }
  }
}

struct McuStartupIo::Dsp::Grant {
  Dsp &dsp;
  sharc::Core &core;
  unsigned int transport;
  bool released;
  std::uint64_t cycles;
  std::optional<SharcClockRatio> audio_clock;
  bool delivered_read_response{};
  std::optional<bool> ready{std::nullopt};
  std::uint64_t elapsed{};
  bool runnable{};
};

SharcWorker &McuStartupIo::Dsp::execution_owner() {
  if (!worker) { throw std::logic_error("SHARC work requires a bound execution owner"); }
  return *worker;
}

void McuStartupIo::Dsp::execute_grant(void *job) {
  auto &slice = *static_cast<Grant *>(job);
  auto &core = slice.core;
  if (slice.released != ((core.state().registers.flags & flag0_sample) != 0)) {
    auto registers = core.registers();
    registers.flags = (registers.flags & ~flag0_sample) | (slice.released ? flag0_sample : 0U);
    core.set_registers(registers);
  }
  const auto outputs = core.flag_outputs();
  slice.ready = (outputs & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  auto &owner = slice.dsp;
  const bool booting = !owner.startup.started();
  auto cycles = slice.cycles;
  if (cycles > 1) {
    try {
      if (owner.spi.state().interrupt_pending || owner.spi.dma_word_request()) { cycles = 1; }
    } catch (const std::exception &) { cycles = 1; }
  }
  slice.elapsed = owner.startup.advance(core,
                                        {.transport = slice.transport,
                                         .cycles = cycles,
                                         .delivered_read_response = slice.delivered_read_response});
  if (slice.audio_clock && owner.application.has_serial_dma()) {
    if (!owner.cadence) { owner.cadence.emplace(*slice.audio_clock); }
    slice.elapsed = owner.cadence->advance(slice.elapsed);
  }
  if (booting) { owner.spi.acknowledge_interrupt(); }
  slice.runnable = core.state().execution != sharc::ExecutionState::sleeping ||
                   core.wake_delayed_idle(SharcStartup::spi_interrupt_source);
}

void McuStartupIo::dispatch_sharc(BoardEvent event) {
  ++periodic_.sharc;
  const auto transport = event.source - first_sharc_event;
  auto &dsp = dsp_devices_.at(transport);
  // When a peer is due at the same timestamp, retire the held clock in source
  // order. A latched input or a bridge delivery still requires the core owner.
  if (group_sharc_application_ && dsp.cadence && held_sharc_read_prefix(transport, 1) == 1) {
    dsp.startup.age_application_foreground(1);
    complete_event(event, event.timestamp + dsp.cadence->advance(1));
    return;
  }
  auto &core = dsps_->at(transport);
  auto delivery = SharcStartup::ReadDelivery::deferred;
  if (group_sharc_application_ && dsp.cadence && !dsp.spi.state().interrupt_pending &&
      sharc_application_inputs_published(transport)) {
    delivery = dsp.startup.advance_held_read(core, transport);
    if (delivery == SharcStartup::ReadDelivery::waiting) {
      const auto following = event.timestamp + dsp.cadence->advance(1);
      complete_event(event, following);
      publish_spi_events({.transport = transport, .cycles = following});
      return;
    }
  }
  auto &owner = dsp.execution_owner();
  Dsp::Grant grant{.dsp = dsp,
                   .core = core,
                   .transport = transport,
                   .released = sharc_release_level(transport),
                   .cycles = scheduler_.grant_cycles(event, arm_cycles_),
                   .audio_clock = audio_clock_,
                   .delivered_read_response = delivery == SharcStartup::ReadDelivery::ready};
  const bool flag0_changed =
      board_trace_.observe != nullptr &&
      grant.released != ((grant.core.state().registers.flags & flag0_sample) != 0);
  owner.submit({.context = &grant, .execute = Dsp::execute_grant});
  try {
    owner.complete();
  } catch (...) {
    if (grant.ready) { publish_sharc_ready(transport, *grant.ready); }
    throw;
  }
  if (flag0_changed) {
    board_trace_.emit({.tick = event.timestamp,
                       .value = static_cast<std::uint64_t>(grant.released),
                       .address = 0,
                       .kind = BoardTraceKind::flag,
                       .transport = static_cast<std::uint8_t>(transport)});
  }
  if (!grant.ready) { throw std::logic_error("SHARC owner did not publish its FLAG sample"); }
  publish_sharc_ready(transport, *grant.ready);
  const auto following_at = event.timestamp + grant.elapsed;
  complete_event(event, grant.runnable ? std::optional{following_at} : std::nullopt);
  // DSP writes can enable an already buffered receive group on a quiet bus.
  publish_spi_events({.transport = transport, .cycles = following_at});
  if (transport == 0 && !scheduler_.state().sources[sharc_serial_event].next &&
      dsp.application.serial_clock_running()) {
    // This source follows both DSPs at the same clock boundary.
    scheduler_.rearm(sharc_serial_event, event.timestamp);
  }
}

void McuStartupIo::dispatch_sharc_serial(BoardEvent event) try {
  ++periodic_.serial;
  if (word_serial_cursor_ && *word_serial_cursor_ != event.timestamp) {
    throw std::logic_error("The direct serial cursor is not at its publication time");
  }
  auto &[first, second] = dsp_devices_;
  if (!first.application.has_serial_dma()) {
    const auto &sources = scheduler_.state().sources;
    for (unsigned int transport = 0; transport < dsp_devices_.size(); ++transport) {
      if (sources[first_spi_dma_event + transport].next) {
        throw std::logic_error("SHARC serial clock started with boot DMA still scheduled");
      }
    }
    for (auto &dsp : dsp_devices_) {
      dsp.dma_trace.kind = BoardTraceKind::application_dma;
      dsp.application.start_serial_dma(
          dsp.control, dsp.spi, dsp.ram_bus.state(), dsp.dma_trace.completions());
    }
  }
  if (board_trace_.observe != nullptr) {
    for (auto &dsp : dsp_devices_) { dsp.dma_trace.tick = event.timestamp; }
  }
  first.application.advance_serial_with(second.application, serial_peer(), event.timestamp);
  if (!direct_serial_ || mcasp_service_due_) { service_mcasp(); }
  if (audio_clock_ && !serial_cadence_) { serial_cadence_.emplace(*audio_clock_); }
  if (direct_serial_) {
    if (!serial_cadence_) { serial_cadence_.emplace(SharcClockRatio{.numerator = 1}); }
    word_serial_cursor_ = event.timestamp + serial_cadence_->advance(1);
    complete_event(event, word_serial_deadline());
  } else {
    const auto elapsed = serial_cadence_ ? serial_cadence_->advance(1) : 1;
    complete_event(event, event.timestamp + elapsed);
  }
  for (unsigned int transport = 0; transport < dsp_devices_.size(); ++transport) {
    publish_spi_events({.transport = transport, .cycles = event.timestamp});
  }
} catch (...) {

  fault_ = McuIoFault{
      .operation = "SHARC serial event", .access = {.size = 0}, .cause = std::current_exception()};
}

std::uint64_t McuStartupIo::word_serial_deadline() {
  constexpr std::uint32_t maximum_projection = 512;
  if (!word_serial_cursor_ || !serial_cadence_) {
    throw std::logic_error("The direct serial owner has no time cursor");
  }
  const auto &[first, second] = dsp_devices_;
  const auto clocks =
      first.application.quiet_serial_clocks(second.application, serial_peer(), maximum_projection);
  auto cadence = *serial_cadence_;
  return *word_serial_cursor_ + cadence.advance(clocks);
}

void McuStartupIo::materialize_word_serial_before(std::uint64_t before) {
  if (!word_serial_cursor_) { return; }
  const auto deadline = scheduler_.state().sources[sharc_serial_event].next;
  if (!deadline || !serial_cadence_) {
    throw std::logic_error("The direct serial owner lost its publication time");
  }
  const auto cut = std::min(before, *deadline);
  if (cut <= *word_serial_cursor_) { return; }
  auto cadence = *serial_cadence_;
  const auto count = 1 + cadence.cycles_fitting(cut - *word_serial_cursor_ - 1);
  auto &[first, second] = dsp_devices_;
  if (!std::in_range<std::uint32_t>(count) ||
      !first.application.advance_exact_quiet_serial_with(
          second.application, serial_peer(), static_cast<std::uint32_t>(count))) {
    const auto peer_event = scheduler_.next();
    std::ostringstream detail;
    detail << "Direct serial projection from " << *word_serial_cursor_ << " to " << *deadline
           << " changed before " << before << " with " << count << " CCLK to materialize";
    if (peer_event) {
      detail << ", next owner " << peer_event->source << " at " << peer_event->timestamp;
    }
    if (dsps_ != nullptr) {
      detail << std::hex << ", DSP0 PC 0x" << dsps_->front().state().registers.pc << ", DSP1 PC 0x"
             << dsps_->back().state().registers.pc;
    }
    throw std::logic_error(detail.str());
  }
  *word_serial_cursor_ += cadence.advance(count);
  serial_cadence_ = cadence;
}

void McuStartupIo::schedule_word_serial() {
  if (!word_serial_cursor_) { return; }
  const auto deadline = word_serial_deadline();
  if (scheduler_.state().sources[sharc_serial_event].next == deadline) { return; }
  scheduler_.park(sharc_serial_event);
  scheduler_.rearm(sharc_serial_event, deadline);
}

std::uint64_t McuStartupIo::limit_on_next_peer(std::uint64_t before) const {
  const auto other = scheduler_.second();
  return other ? std::min(before, other->timestamp) : before;
}

std::uint32_t McuStartupIo::quiet_serial_budget(BoardEvent event, std::uint64_t before) const {
  constexpr std::uint32_t reference_serial_slice = 128;
  constexpr std::uint32_t maximum_word_slice = 512;
  constexpr auto end = std::numeric_limits<std::uint64_t>::max();
  const auto minimum = direct_serial_ ? 1U : 2U;
  if (scheduler_.state().active || before <= event.timestamp ||
      before - event.timestamp < minimum) {
    return 0;
  }
  auto cadence = serial_cadence_.value_or(DspCadence({.numerator = 1}));
  const auto maximum = direct_serial_ ? maximum_word_slice : reference_serial_slice;
  const auto limit =
      std::min<std::uint64_t>(maximum, 1 + cadence.cycles_fitting(before - event.timestamp - 1));
  const auto &[first, second] = dsp_devices_;
  if (limit < minimum || !first.application.has_serial_dma() ||
      !second.application.has_serial_dma() || first.spi.state().interrupt_pending ||
      second.spi.state().interrupt_pending || cadence.advance(limit) > end - event.timestamp) {
    return 0;
  }
  return static_cast<std::uint32_t>(limit);
}

std::optional<std::uint64_t> McuStartupIo::quiet_serial_deadline(BoardEvent event,
                                                                 std::uint64_t before) {
  before = limit_on_next_peer(before);
  const auto limit = quiet_serial_budget(event, before);
  if (limit == 0) { return {}; }
  const auto &[first, second] = dsp_devices_;
  const auto clocks =
      first.application.quiet_serial_clocks(second.application, serial_peer(), limit);
  if (clocks == 0) { return {}; }
  auto cadence = serial_cadence_.value_or(DspCadence({.numerator = 1}));
  return std::min(event.timestamp + cadence.advance(clocks), before);
}

bool McuStartupIo::advance_quiet_sharc_event(BoardEvent event, std::uint64_t horizon) {
  if (horizon == std::numeric_limits<std::uint64_t>::max()) { return false; }
  const auto before = limit_on_next_peer(horizon + 1);
  if (event.source == sharc_serial_event) { return advance_quiet_sharc_serial(event, before); }
  return sharc_core_source(event.source) && advance_held_sharc_read(event, before);
}

bool McuStartupIo::advance_quiet_sharc_serial(BoardEvent event, std::uint64_t before) try {
  const auto limit = quiet_serial_budget(event, before);
  if (limit == 0) { return false; }
  auto &[first, second] = dsp_devices_;
  const auto clocks =
      first.application.advance_quiet_serial_with(second.application, serial_peer(), limit);
  if (clocks == 0) { return false; }
  auto cadence = serial_cadence_.value_or(DspCadence({.numerator = 1}));
  const auto last = event.timestamp + cadence.advance(clocks - 1);
  const auto next = last + cadence.advance(1);
  const std::array advanced{
      BoardIdleAdvance{.source = event.source, .events = clocks, .last = last, .next = next}};
  scheduler_.advance_idle_sources(std::min(next, before), advanced);
  if (serial_cadence_) { serial_cadence_ = cadence; }
  return true;
} catch (...) {

  fault_ = McuIoFault{
      .operation = "SHARC serial event", .access = {.size = 0}, .cause = std::current_exception()};
  return true;
}

void McuStartupIo::Dsp::execute_application_grant(void *job) {
  auto &grant = *static_cast<ApplicationGrant *>(job);
  grant.result = grant.startup->run_application_window(*grant.core, grant.clocks);
}

std::uint32_t McuStartupIo::application_grant_prefix(unsigned int transport,
                                                     std::uint64_t limit) const {
  const auto &dsp = dsp_devices_.at(transport);
  const auto &core = dsps_->at(transport);
  const auto pc = core.state().registers.pc;
  // Dispatch a fresh IOP instruction at its issue clock. An already held read
  // can leave the core untouched until its bridge reaches a delivery.
  if (!dsp.cadence || !dsp.application.has_serial_dma() || dsp.spi.state().interrupt_pending ||
      ((dsp.application.instruction_pending() || dsp.application.timed_instruction(pc)) &&
       !dsp.application.waiting_read_at(pc))) {
    return 0;
  }
  if (!sharc_application_inputs_published(transport)) { return 0; }
  return dsp.startup.application_window_limit(core, {.transport = transport, .cycles = limit});
}

bool McuStartupIo::sharc_application_inputs_published(unsigned int transport) const {
  const auto &core = dsps_->at(transport);
  const auto flags = core.flag_outputs();
  const auto ready = (flags & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  const auto ready_pin = static_cast<std::uint16_t>(1U << ((transport * 2) + 1));
  const auto published = gpio_.state().banks[dsp_handshake_bank].input.value;
  return ready == ((published & ready_pin) != 0) &&
         sharc_release_level(transport) == ((core.state().registers.flags & flag0_sample) != 0);
}

std::uint32_t McuStartupIo::held_sharc_read_prefix(unsigned int transport,
                                                   std::uint64_t limit) const {
  if (dsps_ == nullptr || !dsp_devices_.at(transport).application.waiting_read_at(
                              dsps_->at(transport).state().registers.pc)) {
    return 0;
  }
  return application_grant_prefix(transport, limit);
}

std::optional<McuStartupIo::SharcReadWait>
McuStartupIo::plan_held_sharc_read(BoardEvent event, std::uint64_t before) const {
  const auto transport = event.source - first_sharc_event;
  const auto &device = dsp_devices_.at(transport);
  if (!device.cadence || scheduler_.state().active || before <= event.timestamp ||
      before >= future_sharc_counter_limit) {
    return {};
  }
  auto cadence = *device.cadence;
  constexpr std::uint64_t bridge_window = 512;
  const auto budget =
      std::min(bridge_window, 1 + cadence.cycles_fitting(before - event.timestamp - 1));
  const auto clocks = held_sharc_read_prefix(transport, budget);
  if (clocks == 0) { return {}; }
  const auto last = event.timestamp + cadence.advance(clocks - 1);
  const auto next = last + cadence.advance(1);
  return SharcReadWait{
      .advance = {.source = event.source, .events = clocks, .last = last, .next = next},
      .cadence = cadence};
}

bool McuStartupIo::advance_held_sharc_read(BoardEvent event, std::uint64_t before) {
  const auto wait = plan_held_sharc_read(event, before);
  if (!wait) { return false; }
  auto &device = dsp_devices_.at(event.source - first_sharc_event);
  const auto &advance = wait->advance;
  const auto cut = std::min(before, advance.next);
  materialize_word_serial_before(cut);
  device.startup.age_application_foreground(static_cast<std::uint32_t>(advance.events));
  const std::array advances{advance};
  scheduler_.advance_idle_sources(cut, advances);
  device.cadence = wait->cadence;
  schedule_word_serial();
  return true;
}

std::uint64_t McuStartupIo::limit_sharc_pair_on_calendar(std::uint64_t before) const {
  const auto &sources = scheduler_.state().sources;
  for (unsigned int index = 0; index < sources.size(); ++index) {
    if (!sharc_window_source(index)) {
      before = std::min(before, sources[index].next.value_or(before));
    }
  }
  return before;
}

std::optional<McuStartupIo::SharcPairWindow>
McuStartupIo::plan_sharc_application_pair(std::uint64_t before) {
  constexpr std::uint64_t reference_application_slice = 32;
  constexpr std::uint64_t maximum_word_slice = 512;
  const auto maximum_application_slice =
      direct_serial_ ? maximum_word_slice : reference_application_slice;
  if (dsps_ == nullptr || !serial_cadence_ || scheduler_.state().active ||
      before >= future_sharc_counter_limit) {
    return {};
  }
  before = limit_sharc_pair_on_calendar(before);
  const auto &sources = scheduler_.state().sources;
  const auto &[first, peer] = dsp_devices_;
  if (!first.cadence || !peer.cadence) { return {}; }
  std::array cadences{*first.cadence, *peer.cadence, *serial_cadence_};
  for (std::size_t index = 0; index < sharc_pair_sources.size(); ++index) {
    if (!sharc_window_source(sharc_pair_sources[index])) { continue; }
    const auto start = sources[sharc_pair_sources[index]].next;
    if (!start || *start >= before) { continue; }
    auto &cadence = cadences[index];
    const auto bound =
        std::min(maximum_application_slice, 1 + cadence.cycles_fitting(before - *start - 1));
    const bool serial = index == dsp_devices_.size();
    const auto limit = serial
                           ? first.application.quiet_serial_clocks(
                                 peer.application, serial_peer(), static_cast<std::uint32_t>(bound))
                           : application_grant_prefix(static_cast<unsigned int>(index), bound);
    // An owner that cannot advance has its first possible effect at its own
    // scheduled timestamp. An earlier owner can still run up to that point.
    const auto minimum = serial && direct_serial_ ? 1U : 2U;
    const auto elapsed = limit >= minimum ? cadence.advance(limit) : 0;
    before = *start + std::min(before - *start, elapsed);
  }
  auto window = quiet_sharc_pair_schedule(before);
  if (!window) { return {}; }
  for (std::size_t owner = 0; owner < window->held_reads.size(); ++owner) {
    window->held_reads[owner] =
        window->advances[owner].events != 0 &&
        dsp_devices_[owner].application.waiting_read_at(dsps_->at(owner).state().registers.pc);
  }
  return window;
}

std::optional<McuStartupIo::SharcPairWindow>
McuStartupIo::quiet_sharc_pair_schedule(std::uint64_t before) const {
  const auto &[first, peer] = dsp_devices_;
  if (!first.cadence || !peer.cadence || !serial_cadence_) { return {}; }
  const auto &sources = scheduler_.state().sources;
  const std::array cadences{*first.cadence, *peer.cadence, *serial_cadence_};
  SharcPairWindow plan{.before = before, .advances = {}, .cadences = cadences};
  for (std::size_t index = 0; index < sharc_pair_sources.size(); ++index) {
    if (!sharc_window_source(sharc_pair_sources[index])) { continue; }
    const auto start = sources[sharc_pair_sources[index]].next;
    if (!start || *start >= before) { continue; }
    const auto count = 1 + cadences[index].cycles_fitting(before - *start - 1);
    const auto minimum = index == dsp_devices_.size() && direct_serial_ ? 1U : 2U;
    if (count < minimum) { return {}; }
    const auto last = *start + plan.cadences[index].advance(count - 1);
    plan.advances[index] = {.source = sharc_pair_sources[index],
                            .events = count,
                            .last = last,
                            .next = last + plan.cadences[index].advance(1)};
  }
  if (plan.advances[0].events == 0 && plan.advances[1].events == 0) { return {}; }
  return plan;
}

bool McuStartupIo::advance_sharc_application_pair(std::uint64_t horizon) try {
  if (horizon >= future_sharc_counter_limit) { return false; }
  const auto pair = speculate_sharc_pair(horizon + 1);
  if (!pair) { return false; }
  publish_sharc_pair(*pair);
  return true;
} catch (...) {

  fault_ = McuIoFault{.operation = "paired SHARC application grant",
                      .access = {.size = 0},
                      .cause = std::current_exception()};
  return true;
}

std::uint64_t McuStartupIo::sharc_pair_cut(const PendingSharcPair &pair) const {
  auto before = pair.window.before;
  for (std::size_t index = 0; index < pair.progress.size(); ++index) {
    if (pair.window.held_reads[index]) { continue; }
    const auto clocks = pair.progress[index].clocks;
    const auto &advance = pair.window.advances[index];
    if (clocks >= advance.events) { continue; }
    const auto first = scheduler_.state().sources[advance.source].next;
    auto cadence = dsp_devices_[index].cadence;
    if (!first || !cadence) {
      throw std::logic_error("A speculative SHARC grant lost its scheduled clock");
    }
    before = std::min(before, *first + cadence->advance(clocks));
  }
  return before;
}

void McuStartupIo::stamp_sharc_pair(PendingSharcPair &pair) const {
  for (std::size_t index = 0; index < pair.progress.size(); ++index) {
    if (pair.window.held_reads[index] || pair.window.advances[index].events == 0) { continue; }
    const auto &progress = pair.progress[index];
    auto &advance = pair.window.advances[index];
    const auto start = scheduler_.state().sources[advance.source].next;
    auto cadence = dsp_devices_[index].cadence;
    if (!start || !cadence || progress.instructions == 0 ||
        progress.last_issue >= progress.clocks) {
      throw std::logic_error("The native SHARC grant lost its last issue or clock phase");
    }
    const auto last = *start + cadence->advance(progress.last_issue);
    const auto delay = cadence->advance(progress.clocks - progress.last_issue);
    if (last >= pair.window.before || delay < pair.window.before - last ||
        delay > std::numeric_limits<std::uint64_t>::max() - last) {
      throw std::logic_error("The native SHARC issue clock escaped its paired board boundary");
    }
    advance.events = progress.instructions;
    advance.last = last;
    advance.next = last + delay;
    pair.window.cadences[index] = *cadence;
  }
}

std::optional<std::array<bool, 2>> McuStartupIo::prepare_sharc_pair_retry(PendingSharcPair &pair,
                                                                          std::uint64_t before) {
  // The earlier admission covers this shorter interval. Only its retirement
  // cursors need to change. Native work has not published outside either owner.
  auto shortened = quiet_sharc_pair_schedule(limit_sharc_pair_on_calendar(before));
  if (!shortened) { return {}; }
  shortened->held_reads = pair.window.held_reads;
  const auto &[first, peer] = dsp_devices_;
  const auto serial_clocks = static_cast<std::uint32_t>(shortened->advances[2].events);
  if (serial_clocks != 0 && first.application.quiet_serial_clocks(
                                peer.application, serial_peer(), serial_clocks) != serial_clocks) {
    return {};
  }
  std::array<bool, 2> retry{};
  for (std::size_t owner = 0; owner < retry.size(); ++owner) {
    if (shortened->held_reads[owner]) { continue; }
    const auto &progress = pair.progress[owner];
    const auto clocks = shortened->advances[owner].events;
    if (progress.clocks == clocks && progress.instructions != 0 && progress.last_issue < clocks) {
      continue;
    }
    abort_sharc_owner(pair, owner);
    pair.progress[owner] = {};
    retry[owner] = clocks != 0;
  }
  pair.window = *shortened;
  return retry;
}

std::optional<McuStartupIo::PendingSharcPair>
McuStartupIo::speculate_sharc_pair(std::uint64_t before) {
  const auto plan = plan_sharc_application_pair(before);
  if (!plan) { return {}; }
  return speculate_sharc_pair(*plan);
}

std::optional<McuStartupIo::PendingSharcPair>
McuStartupIo::speculate_sharc_pair(SharcPairWindow window) {
  auto pair = snapshot_sharc_pair(window);
  try {
    execute_application_grants(pair, {true, true});
    const auto cut = sharc_pair_cut(pair);
    if (cut != pair.window.before) {
      const auto retry = prepare_sharc_pair_retry(pair, cut);
      if (!retry) {
        abort_sharc_pair(pair);
        return {};
      }
      execute_application_grants(pair, *retry);
      if (sharc_pair_cut(pair) != pair.window.before) {
        abort_sharc_pair(pair);
        return {};
      }
    }
    stamp_sharc_pair(pair);
    return pair;
  } catch (...) {
    abort_sharc_pair(pair);
    throw;
  }
}

void McuStartupIo::settle_sharc_pair(std::optional<std::uint64_t> through) {
  arm_sharc_window_.reset();
  finish_arm_sharc_window();
  const auto candidate = std::exchange(pending_sharc_pair_, {});
  if (!candidate) { return; }
  const auto &window = candidate->window;
  const auto &due = window.advances;
  const auto last = std::ranges::max(due, {}, &BoardIdleAdvance::last).last;
  if (through && *through >= last) {
    publish_sharc_pair(*candidate);
  } else {
    abort_sharc_pair(*candidate);
  }
}

void McuStartupIo::publish_sharc_pair(const PendingSharcPair &pair) {
  const auto &[before, advances, cadences, held_reads] = pair.window;
  auto &[first, peer] = dsp_devices_;
  const auto clocks = static_cast<std::uint32_t>(advances[2].events);
  const auto serial = serial_peer();
  materialize_word_serial_before(before);
  if (clocks != 0 &&
      !first.application.advance_exact_quiet_serial_with(peer.application, serial, clocks)) {
    abort_sharc_pair(pair);
    throw std::logic_error("A device left its quiet interval before SHARC publication");
  }
  for (std::size_t owner = 0; owner < held_reads.size(); ++owner) {
    const auto elapsed = held_reads[owner] ? static_cast<std::uint32_t>(advances[owner].events)
                                           : pair.progress[owner].clocks;
    if (elapsed != 0) { dsp_devices_[owner].startup.age_application_foreground(elapsed); }
  }
  auto published = advances;
  const auto accepted = std::ranges::copy_if(
      advances, published.begin(), [](const auto &advance) { return advance.events != 0; });
  scheduler_.advance_idle_sources(before, std::span(published.begin(), accepted.out));
  for (std::size_t owner = 0; owner < held_reads.size(); ++owner) {
    if (!held_reads[owner] && advances[owner].events != 0) {
      dsp_devices_[owner].startup.commit_application_window();
    }
  }
  first.cadence = cadences[0];
  peer.cadence = cadences[1];
  if (!word_serial_cursor_) { serial_cadence_ = cadences[2]; }
  schedule_word_serial();
  paired_native_clocks_[0] += pair.progress[0].clocks;
  paired_native_clocks_[1] += pair.progress[1].clocks;
  paired_ram_packets_[0] += pair.progress[0].ram_packets;
  paired_ram_packets_[1] += pair.progress[1].ram_packets;
  longest_native_grant_ = std::max({longest_native_grant_,
                                    std::uint64_t{pair.progress[0].clocks},
                                    std::uint64_t{pair.progress[1].clocks}});
  if (std::has_single_bit(++paired_grants_)) {
    std::clog << "Paired SHARC grants " << paired_grants_ << " at board clock " << before
              << ", native CCLK " << paired_native_clocks_[0] << ' ' << paired_native_clocks_[1]
              << ", RAM packets " << paired_ram_packets_[0] << ' ' << paired_ram_packets_[1]
              << '\n';
  }
}

void McuStartupIo::abort_sharc_owner(const PendingSharcPair &pair, std::size_t owner) {
  const auto &snapshot = pair.initial.at(owner);
  if (!snapshot) { return; }
  dsp_devices_.at(owner).startup.abort_application_window();
  dsps_->at(owner).restore(*snapshot);
}

void McuStartupIo::abort_sharc_pair(const PendingSharcPair &pair) {
  for (std::size_t owner = 0; owner < dsp_devices_.size(); ++owner) {
    abort_sharc_owner(pair, owner);
  }
}

std::optional<McuStartupIo::SharcPairWindow>
McuStartupIo::certify_arm_sharc_window(const SharcPairWindow &window) const {
  auto before = window.before;
  const auto &sources = scheduler_.state().sources;
  for (std::size_t owner = 0; owner < window.held_reads.size(); ++owner) {
    const auto &advance = window.advances[owner];
    if (advance.events == 0 || window.held_reads[owner]) { continue; }
    const auto &core = dsps_->at(owner);
    const auto prefix = core.foreground_prefix();
    if (prefix < advance.events && core.fixed_point_branch_cycles() == 0) {
      auto cadence = dsp_devices_[owner].cadence;
      const auto start = sources[advance.source].next;
      if (!cadence || !start) {
        throw std::logic_error("A SHARC prefix must have a scheduled start");
      }
      const auto end = *start + cadence->advance(prefix);
      before = std::min(before, end);
    }
  }
  // Every source due in this shorter interval was admitted in the original
  // plan. Only the issue count and cadence at the new boundary change.
  auto certified =
      before == window.before ? std::optional{window} : quiet_sharc_pair_schedule(before);
  if (!certified) { return {}; }
  for (std::size_t owner = 0; owner < window.held_reads.size(); ++owner) {
    if (!window.held_reads[owner] && certified->advances[owner].events != 0) {
      certified->held_reads = window.held_reads;
      return certified;
    }
  }
  return {};
}

McuStartupIo::PendingSharcPair McuStartupIo::snapshot_sharc_pair(SharcPairWindow window) {
  PendingSharcPair pair{.window = window, .initial = {}, .progress = {}};
  for (std::size_t owner = 0; owner < window.held_reads.size(); ++owner) {
    if (!window.held_reads[owner] && window.advances[owner].events != 0) {
      pair.initial[owner] = dsps_->at(owner).save();
    }
  }
  return pair;
}

void McuStartupIo::start_application_grants(PendingSharcPair &pair,
                                            const std::array<bool, 2> &selected) {
  const auto &advances = pair.window.advances;
  try {
    for (std::size_t owner = 0; owner < pair.jobs.size(); ++owner) {
      if (!selected[owner] || pair.window.held_reads[owner] || advances[owner].events == 0) {
        continue;
      }
      auto &job = pair.jobs[owner];
      job = {.core = &dsps_->at(owner),
             .startup = &dsp_devices_[owner].startup,
             .clocks = static_cast<std::uint32_t>(advances[owner].events)};
      dsp_devices_[owner].execution_owner().submit(
          {.context = &job, .execute = Dsp::execute_application_grant});
      pair.running[owner] = true;
    }
  } catch (...) {
    std::rethrow_exception(finish_application_grants(pair, std::current_exception()));
  }
}

std::exception_ptr McuStartupIo::finish_application_grants(PendingSharcPair &pair,
                                                           std::exception_ptr fault) noexcept {
  for (std::size_t owner = 0; owner < pair.jobs.size(); ++owner) {
    if (!std::exchange(pair.running[owner], false)) { continue; }
    try {
      dsp_devices_[owner].execution_owner().complete();
      pair.progress[owner] = pair.jobs[owner].result;
    } catch (...) {
      if (!fault) { fault = std::current_exception(); }
    }
  }
  return fault;
}

void McuStartupIo::execute_application_grants(PendingSharcPair &pair,
                                              const std::array<bool, 2> &selected) {
  start_application_grants(pair, selected);
  if (const auto fault = finish_application_grants(pair)) { std::rethrow_exception(fault); }
}

void McuStartupIo::finish_arm_sharc_window() {
  if (!pending_sharc_pair_ || !std::ranges::contains(pending_sharc_pair_->running, true)) {
    return;
  }
  auto &pair = *pending_sharc_pair_;
  try {
    if (const auto fault = finish_application_grants(pair)) { std::rethrow_exception(fault); }
    if (sharc_pair_cut(pair) != pair.window.before) {
      throw std::logic_error("An overlapping SHARC run left its certified ARM window");
    }
    stamp_sharc_pair(pair);
    if (std::has_single_bit(++overlapping_arm_windows_)) {
      std::clog << "Overlapping ARM and SHARC windows " << overlapping_arm_windows_
                << " before board clock " << pair.window.before << '\n';
    }
  } catch (...) {
    abort_sharc_pair(pair);
    pending_sharc_pair_.reset();
    throw;
  }
}

armv5::RunResult McuStartupIo::run_arm_until(std::uint64_t deadline, armv5::InterruptLines lines) {
  if (mcu_ == nullptr) { throw std::logic_error("An ARM owner must be bound before execution"); }
  const auto planned = std::exchange(arm_sharc_window_, {});
  if (!planned) { return mcu_->run_until(deadline, lines); }
  if (deadline != arm_grant_.end || deadline > planned->before ||
      planned->before - deadline != arm_grant_.bus_wait) {
    throw std::logic_error("An overlapping ARM run needs the published SHARC boundary");
  }
  // The DSPs can change only their own registers and SRAM before this cut.
  // A shared ARM access collects their results before it touches the board.
  auto &pair = pending_sharc_pair_.emplace(snapshot_sharc_pair(*planned));
  try {
    start_application_grants(pair, {true, true});
    auto result = mcu_->run_until(deadline, lines);
    finish_arm_sharc_window();
    return result;
  } catch (...) {
    auto fault = std::current_exception();
    if (pending_sharc_pair_) {
      fault = finish_application_grants(*pending_sharc_pair_, fault);
      abort_sharc_pair(*pending_sharc_pair_);
      pending_sharc_pair_.reset();
    }
    std::rethrow_exception(fault);
  }
}

SharcApplicationIo::SerialPeer McuStartupIo::serial_peer() noexcept {
  const bool reference_audio = !direct_serial_ && board_trace_.observe != nullptr;
  return {.owner = this,
          .observe = exchange_mcasp_serial,
          .observe_dac = dac_sink_ != nullptr && reference_audio ? sample_dac : nullptr,
          .observe_dac_word = dac_sink_ != nullptr && !reference_audio ? observe_dac_word : nullptr,
          .held_input = held_serial_input,
          .trace = board_trace_,
          .word_transport = direct_serial_,
          .mcasp_clock = advance_mcasp_word_clock,
          .mcasp_word_start = start_mcasp_word,
          .mcasp_word_finish = finish_mcasp_word,
          .mcasp_quiet = mcasp_word_clock_quiet};
}

std::optional<SharcApplicationIo::HeldSerialInput> McuStartupIo::held_serial_input(
    const void *owner, SharcSportLines lines, DacSerialPins pins) noexcept {
  const auto &board = *static_cast<const McuStartupIo *>(owner);
  const auto &mcasp = board.mcasp1_;
  if ((board.dac_sink_ != nullptr && board.board_trace_.observe != nullptr &&
       !board.dac_.can_repeat_sample(pins)) ||
      mcasp.dma_requested(false) || mcasp.dma_requested(true) ||
      mcasp.interrupt_pending() != board.mcasp_irq_) {
    return {};
  }
  const auto stable = mcasp.stable_serial_output(
      {.clock = lines.clock, .frame = lines.frame, .receive = lines.data.front()});
  if (!stable) { return {}; }
  return SharcApplicationIo::HeldSerialInput{.data = stable->data};
}

void McuStartupIo::service_mcasp() {
  constexpr unsigned int receive_channel = 2;
  constexpr unsigned int transmit_channel = 3;
  const bool received = mcasp1_.dma_requested(false) &&
                        edma_.transfer_fifo(receive_channel, this, transfer_mcasp_dma);
  mcasp_rx_serviced_ |= received;
  const bool transmitted = mcasp1_.dma_requested(true) &&
                           edma_.transfer_fifo(transmit_channel, this, transfer_mcasp_dma);
  mcasp_tx_serviced_ |= transmitted;
  // An enabled DMA may expose another transfer. A disabled channel waits for
  // a committed EDMA or McASP change before testing the same request again.
  mcasp_service_due_ =
      (received && mcasp1_.dma_requested(false)) || (transmitted && mcasp1_.dma_requested(true));
  // AM1705 SPRS657F Table 6-6 routes combined McASP RX/TX interrupts to source 54.
  constexpr unsigned int mcasp_source = 54;
  const bool interrupt = mcasp1_.interrupt_pending();
  if (interrupt && !mcasp_irq_) { aintc_.pulse(mcasp_source); }
  mcasp_irq_ = interrupt;
}

std::optional<bool> McuStartupIo::exchange_mcasp_serial(void *owner, SharcSportLines lines) {
  return static_cast<McuStartupIo *>(owner)->mcasp1_.observe(
      {.clock = lines.clock, .frame = lines.frame, .receive = lines.data.front()});
}

void McuStartupIo::sample_dac(void *owner, DacSerialPins pins, std::uint64_t timestamp) noexcept {
  auto &board = *static_cast<McuStartupIo *>(owner);
  if (const auto frame = board.dac_.sample(pins, timestamp)) {
    board.publish_dac(*frame, timestamp);
  }
}

void McuStartupIo::advance_mcasp_word_clock(void *owner,
                                            bool level,
                                            bool rising,
                                            bool /*frame_known*/) {
  auto &board = *static_cast<McuStartupIo *>(owner);
  auto &mcasp = board.mcasp1_;
  if (mcasp.serial_fifo_service_pending()) { mcasp.service_serial_fifos(); }
  Mcasp::SerialControlWait elapsed{};
  if (const auto wait = mcasp.serial_control_wait()) {
    if (wait->rising_edges != 0) {
      elapsed.rising_edges = static_cast<unsigned int>(rising);
    } else {
      elapsed.following_samples = 1;
    }
  }
  mcasp.advance_serial_controls(level, elapsed);
  board.mcasp_service_due_ = true;
}

std::optional<std::uint32_t>
McuStartupIo::start_mcasp_word(void *owner, bool starts_frame, bool /*frame*/) {
  auto &board = *static_cast<McuStartupIo *>(owner);
  constexpr unsigned int slots = 12;
  if (starts_frame) {
    if (!board.mcasp1_.tdm_released()) { return {}; }
    if (board.mcasp_frame_words_ != 0) {
      throw std::runtime_error("McASP started a frame with outstanding words");
    }
    board.mcasp_frame_words_ = slots;
  }
  if (board.mcasp_frame_words_ == 0) { return {}; }
  const auto word = board.mcasp1_.begin_tdm_word(starts_frame);
  board.mcasp_service_due_ = true;
  return word;
}

void McuStartupIo::finish_mcasp_word(void *owner,
                                     bool /*frame*/,
                                     std::optional<std::uint32_t> received) {
  auto &board = *static_cast<McuStartupIo *>(owner);
  if (board.mcasp_frame_words_ == 0) { return; }
  board.mcasp1_.complete_tdm_word(received);
  --board.mcasp_frame_words_;
  board.mcasp_service_due_ = true;
}

bool McuStartupIo::mcasp_word_clock_quiet(const void *owner) {
  const auto &board = *static_cast<const McuStartupIo *>(owner);
  const auto &mcasp = board.mcasp1_;
  return !board.mcasp_service_due_ && !mcasp.serial_control_wait() &&
         !mcasp.serial_fifo_service_pending();
}

void McuStartupIo::observe_dac_word(void *owner,
                                    const SharcStereoWordEvent &word,
                                    std::uint64_t timestamp) noexcept {
  auto &board = *static_cast<McuStartupIo *>(owner);
  switch (word.stage) {
    case SharcStereoWordEvent::Stage::synchronize: board.dac_.synchronize_half(word.high); break;
    case SharcStereoWordEvent::Stage::start:
      if (board.direct_serial_ && !board.direct_dac_phase_) {
        board.dac_.synchronize_half(word.high);
        board.direct_dac_phase_ = true;
        break;
      }
      if (const auto frame = board.dac_.begin_half(word.high)) {
        board.publish_dac(*frame, timestamp);
      }
      break;
    case SharcStereoWordEvent::Stage::complete:
      board.dac_.complete_half(word.high, {.words = word.words, .last_edge = timestamp});
      break;
    default: std::terminate();
  }
}

void McuStartupIo::publish_dac(const DacSerialFrame &frame,
                               std::uint64_t timestamp) const noexcept {
  board_trace_.emit({.tick = timestamp,
                     .value = frame.low.last_edge,
                     .address = 0,
                     .kind = BoardTraceKind::dac_delivery});
  dac_sink_(dac_owner_, frame);
}

std::span<std::byte>
McuStartupIo::mcasp_dma_memory(std::uint32_t address, std::size_t bytes, bool writing) const {
  // The receive buffers are beyond the loaded CODE image. Qualify writes
  // only inside the two DDR arrays selected by the guest's initial PaRAM.
  constexpr std::uint32_t first_receive_buffer = 0xc03345c0;
  constexpr std::uint32_t receive_buffer_limit = 0xc07345c0;
  if (writing && (address < first_receive_buffer || address >= receive_buffer_limit ||
                  bytes > receive_buffer_limit - address)) {
    throw std::runtime_error("McASP receive DMA lies outside the qualified DDR buffers");
  }
  for (const auto &window : mcasp_dma_ram_) {
    if (window.space != armv5::Memory::Space::bus || address < window.address ||
        (writing ? !window.writable : !window.readable)) {
      continue;
    }
    const auto offset = address - window.address;
    if (offset <= window.bytes.size() && bytes <= window.bytes.size() - offset) {
      return window.bytes.subspan(offset, bytes);
    }
  }
  throw std::runtime_error("McASP DMA memory endpoint is outside board RAM");
}

void McuStartupIo::transfer_mcasp_dma(void *owner, const EdmaFifoFrame &request) {
  auto &board = *static_cast<McuStartupIo *>(owner);
  const bool transmitting = request.destination.fixed;
  const auto fixed = transmitting ? request.destination : request.source;
  const auto memory = transmitting ? request.source : request.destination;
  constexpr unsigned int word_bytes = 4;
  constexpr unsigned int byte_bits = 8;
  constexpr std::uint32_t byte_mask = 0xff;
  constexpr unsigned int fifo_words = 64;
  constexpr unsigned int fifo_offset = 0x2000;
  const auto words_per_array = request.array_bytes / word_bytes;
  const auto words = std::size_t{words_per_array} * request.arrays;
  if (fixed.address != mcasp1_base + fifo_offset || words > fifo_words) {
    throw std::runtime_error("McASP EDMA frame selects an unsupported data port or count");
  }
  std::array<std::span<std::byte>, fifo_words> arrays{};
  for (std::size_t index = 0; index < request.arrays; ++index) {
    const auto step = static_cast<std::int32_t>(index) * memory.array_index;
    const auto address = static_cast<std::uint32_t>(std::int64_t{memory.address} + step);
    arrays[index] = board.mcasp_dma_memory(address, request.array_bytes, !transmitting);
  }
  std::array<std::uint32_t, fifo_words> buffer{};
  auto data = std::span(buffer).first(words);
  if (!transmitting) { board.mcasp1_.dma_read(data); }
  for (std::size_t array = 0; array < request.arrays; ++array) {
    for (std::size_t word = 0; word < words_per_array; ++word) {
      auto &value = buffer[(array * words_per_array) + word];
      const auto bytes = arrays[array].subspan(word * word_bytes, word_bytes);
      for (unsigned int offset = 0; offset < word_bytes; ++offset) {
        const auto shift = offset * byte_bits;
        if (transmitting) {
          value |= std::to_integer<std::uint32_t>(bytes[offset]) << shift;
        } else {
          bytes[offset] = static_cast<std::byte>((value >> shift) & byte_mask);
        }
      }
    }
  }
  if (transmitting) { board.mcasp1_.dma_write(data); }
}

bool McuStartupIo::sharc_release_level(unsigned int transport) const {
  // Each port has a release output followed by a readiness input in GPIO bank 3.
  const auto release = static_cast<std::uint16_t>(1U << (transport * 2));
  const auto drive = gpio_.drives()[dsp_handshake_bank];
  return (drive.enabled & drive.high & release) != 0;
}

void McuStartupIo::publish_sharc_ready(unsigned int transport, bool ready) {
  const auto readiness = static_cast<std::uint16_t>(1U << ((transport * 2) + 1));
  auto input = gpio_.state().banks[dsp_handshake_bank].input;
  if (ready != ((input.value & readiness) != 0)) {
    input.value = static_cast<std::uint16_t>((input.value & ~readiness) | (ready ? readiness : 0U));
    gpio_.sample(dsp_handshake_bank, input);
    board_trace_.emit({.tick = scheduler_.state().frontier,
                       .value = static_cast<std::uint64_t>(ready),
                       .address = 1,
                       .kind = BoardTraceKind::flag,
                       .transport = static_cast<std::uint8_t>(transport)});
  }
}

void McuStartupIo::complete_event(BoardEvent event, std::optional<std::uint64_t> following) {
  scheduler_.retire(event);
  scheduler_.complete(event, following);
  if (event.source == psc_event) {
    schedule_spi(event.timestamp);
  } else if (event.source == spi_event) {
    for (unsigned int transport = 0; transport < dsp_devices_.size(); ++transport) {
      publish_spi_events({.transport = transport, .cycles = event.timestamp});
    }
  } else if (event.source >= first_spi_dma_event && event.source < first_sharc_event) {
    publish_spi_events(
        {.transport = event.source - first_spi_dma_event, .cycles = event.timestamp});
  }
}

void McuStartupIo::publish_spi_events(DspBoundary boundary) {
  const auto [transport, cycles] = boundary;
  auto &dsp = dsp_devices_.at(transport);
  const auto dma = first_spi_dma_event + transport;
  if (!dsp.application.has_serial_dma() && !scheduler_.state().sources[dma].next &&
      dsp.spi.dma_word_request()) {
    scheduler_.rearm(dma, cycles + spi_dma_period);
  }
  if (dsps_ == nullptr || !dsp.spi.state().interrupt_pending) { return; }
  if (!dsp.startup.started()) {
    const auto event = first_sharc_event + transport;
    if (!scheduler_.state().sources[event].next) { scheduler_.rearm(event, cycles + 1); }
    return;
  }
  const auto event = first_sharc_event + transport;

  struct Interrupt {
    sharc::Core &core;
    bool parked;
    bool wake{};
  } interrupt{.core = dsps_->at(transport), .parked = !scheduler_.state().sources[event].next};

  auto &owner = dsp.execution_owner();
  owner.submit({.context = &interrupt, .execute = [](void *context) {
                  auto &input = *static_cast<Interrupt *>(context);
                  constexpr auto source = SharcStartup::spi_interrupt_source;
                  input.core.latch_interrupt(source);
                  input.wake = input.parked && input.core.wake_delayed_idle(source);
                }});
  owner.complete();
  if (interrupt.wake) { scheduler_.rearm(event, cycles + 1); }
  dsp.spi.acknowledge_interrupt();
}

void McuStartupIo::schedule_usb(std::uint64_t cycles) {
  const auto &sources = scheduler_.state().sources;
  if (usb0_.resetting() && !sources[usb_reset_event].next) {
    scheduler_.rearm(usb_reset_event, cycles + usb_reset_cycles);
  }
  if (syscfg_.usb_phy_can_lock() && !syscfg_.usb_phy_locked()) {
    if (!sources[usb_phy_lock_event].next) {
      scheduler_.rearm(usb_phy_lock_event, cycles + usb_phy_lock_cycles);
    }
  } else if (sources[usb_phy_lock_event].next) {
    scheduler_.park(usb_phy_lock_event);
  }
}

void McuStartupIo::schedule_spi(std::uint64_t cycles) try {
  const auto reset = gpio_.drives()[dsp_reset_bank];
  const bool released = (reset.enabled & reset.high & dsp_reset_signal) != 0;
  if (released && !dsp_reset_released_) {
    for (auto &dsp : dsp_devices_) { spi_bus_.release_receiver(dsp.spi); }
    dsp_reset_released_ = true;
  } else if (!released && dsp_reset_released_) {
    throw std::runtime_error("SHARC reset reasserted during the boot receive sequence");
  }
  const auto delay = spi0_.next_event();
  const auto scheduled = scheduler_.state().sources[spi_event].next;
  if (!delay) {
    if (scheduled) { scheduler_.park(spi_event); }
    spi_character_started_ = false;
  }
  if (spi_character_started_) {
    spi_bus_.check_character_selects();
  } else if (spi_nor_.selected() || dsp_reset_released_ || delay) {
    spi_bus_.observe_character_selects();
  }
  if (delay && !scheduled) {
    // The setup deadline precedes the character's receive deadline.
    scheduler_.rearm(spi_event, cycles + *delay);
  }
  spi_schedule_pending_ = false;
} catch (...) {

  fault_ = McuIoFault{.operation = "SPI route update",
                      .access = {.address = spi0_base, .size = 0},
                      .cause = std::current_exception()};
}

void McuStartupIo::publish_device_access(std::uint32_t base, bool writing) {
  // The serial event reschedules itself. ARM changes to SPI registers or
  // GPIO outputs are the other inputs to its deadline.
  spi_schedule_pending_ |= base == spi0_base || (writing && base == gpio_base);
  if (writing && (base == mcasp1_base || base == edma_base)) {
    mcasp_service_due_ = true;
    schedule_word_serial();
    if (word_serial_cursor_ && mcu_ != nullptr) { mcu_->request_yield(); }
  }
  if (writing && (base == timer0_base || base == timer1_base)) { schedule_timer_match(); }
  if (writing && base == pruss_base) { publish_pru_inputs(arm_access_cycle(), midi_receive_event); }
  if (writing && (base == pru0_control_base || base == pru1_control_base)) {
    const auto index = base == pru0_control_base ? 0U : 1U;
    if (!pru_controls_[index].instruction_enabled()) { prus_[index].cancel_poll(); }
  }
}

bool McuStartupIo::advance_spi_dma(unsigned int transport) try {
  auto &dsp = dsp_devices_.at(transport);
  constexpr auto iod0 = SharcMemoryMaster::io0;
  const auto request = dsp.spi.dma_word_request();
  if (!request) { throw std::logic_error("SHARC SPI DMA event without a word request"); }
  dsp.ram_bus.request(iod0, *request);
  dsp.ram_bus.advance();
  // Advance the intervening CCLK gap when the previous grant used the active phase.
  if (!dsp.ram_bus.grant(iod0)) { dsp.ram_bus.advance(); }
  dsp.spi.service_dma_word(dsp.ram_bus);
  return dsp.spi.dma_word_request().has_value();
} catch (...) {

  fault_ = McuIoFault{.operation = "SHARC SPI DMA",
                      .access = {.address = spi0_base, .size = 0},
                      .cause = std::current_exception()};
  return false;
}

std::optional<unsigned int> McuStartupIo::advance_spi() {
  try {
    std::optional<unsigned int> delay;
    do {
      if (const auto character = spi0_.character()) {
        if (!spi_character_started_) {
          const auto begin = spi0_.next_event();
          const auto end = spi0_.next_character_event();
          if (!begin || !end || *end <= *begin) {
            throw std::logic_error("Invalid SPI character deadlines");
          }
          spi_bus_.begin_character(*character);
          spi_character_started_ = true;
          return *end - *begin;
        }
        spi0_.complete_character(spi_bus_.exchange_character(*character));
        spi_character_started_ = false;
      } else {
        spi0_.advance_character_boundary();
      }
      spi_bus_.observe_character_selects();
      delay = spi0_.next_event();
    } while (delay == 0);
    return delay;
  } catch (...) {
    fault_ = McuIoFault{.operation = "SPI character event",
                        .access = {.address = spi0_base, .size = 0},
                        .cause = std::current_exception()};
    return {};
  }
}

bool McuStartupIo::timer_clock_enabled() const noexcept {
  return timer0_.clock_enabled() || timer1_.clock_enabled();
}

std::optional<std::uint64_t> McuStartupIo::timer_match_deadline() const noexcept {
  if (!next_auxclk_) { return {}; }
  constexpr auto limit = std::numeric_limits<std::uint64_t>::max();
  const auto clocks =
      std::min(timer0_.next_match().value_or(limit), timer1_.next_match().value_or(limit));
  if (clocks - 1 > (limit - *next_auxclk_) / auxclk_period) { return {}; }
  return *next_auxclk_ + ((clocks - 1) * auxclk_period);
}

void McuStartupIo::schedule_timer_match() {
  const auto deadline = timer_match_deadline();
  const auto queued = scheduler_.state().sources[timer_match_event].next;
  if (deadline == queued) { return; }
  if (queued) { scheduler_.park(timer_match_event); }
  if (deadline) { scheduler_.rearm(timer_match_event, *deadline); }
}

void McuStartupIo::age_timers_through(std::uint64_t timestamp) {
  if (!next_auxclk_ || timestamp < *next_auxclk_) { return; }
  if (const auto deadline = timer_match_deadline(); deadline && timestamp >= *deadline) {
    throw std::logic_error("A Timer64P compare expired before its publication");
  }
  const auto clocks = 1 + ((timestamp - *next_auxclk_) / auxclk_period);
  if (!timer0_.advance_quiet(clocks) || !timer1_.advance_quiet(clocks)) {
    throw std::logic_error("A Timer64P transaction overlapped timer publication");
  }
  next_auxclk_ = auxclk_after(*next_auxclk_ + ((clocks - 1) * auxclk_period));
}

void McuStartupIo::dispatch_timer_match(BoardEvent event) {
  age_timers_through(event.timestamp - 1);
  if (next_auxclk_ != event.timestamp || timer_match_deadline() != event.timestamp) {
    throw std::logic_error("Timer64P event does not match the current deadline");
  }
  const auto timer0_matches = timer0_.clock();
  pulse_timer(timer0_matches, timer0_source12);
  // SPRUH82C Table 13-27, with the inherited PRUSSEVTSEL reset route.
  if (timer0_matches.timer12) { pruss_.pulse(timer0_pruss_event12); }
  pulse_timer(timer1_.clock(), timer1_source12);
  next_auxclk_ = auxclk_after(event.timestamp);
  complete_event(event, timer_match_deadline());
  if (timer0_matches.timer12) { publish_pru_inputs(event.timestamp, event.source); }
}

std::uint64_t McuStartupIo::arm_access_cycle() const noexcept {
  return mcu_ == nullptr || arm_grant_.end <= arm_grant_.begin
             ? arm_cycles_
             : mcu_->state().progress.base_cycles + arm_grant_.bus_wait;
}

void McuStartupIo::synchronize_time_access(std::uint32_t base) {
  if (base == timer0_base || base == timer1_base) { age_timers_through(arm_access_cycle()); }
  if (base == mcasp1_base || base == edma_base) {
    materialize_word_serial_before(arm_access_cycle() + 1);
  }
  if (base == pru0_control_base || base == pru1_control_base) {
    prus_[base == pru0_control_base ? 0 : 1].settle_poll(arm_access_cycle());
  }
}

void McuStartupIo::synchronize_sharc_access() {
  const auto before = std::exchange(quiet_sharc_cut_, {});
  if (!before) { return; }
  const auto issue = sharc_grant_access_cycle(*before);
  // Apply every earlier event, including a tied event, before changing the
  // input or observing the device. A short grant may require scalar dispatch.
  arm_cycles_ = issue;
  settle_sharc_pair(issue);
  dispatch_due_events(issue);
  if (std::has_single_bit(++sharc_arm_accesses_)) {
    std::clog << "ARM accesses ending SHARC-bounded grants " << sharc_arm_accesses_
              << " at board clock " << issue << '\n';
  }
  mcu_->request_yield();
}

std::uint64_t McuStartupIo::sharc_grant_access_cycle(std::uint64_t before) const {
  if (mcu_ == nullptr || arm_grant_.end <= arm_grant_.begin) {
    throw std::logic_error("An ARM bus access needs a published SHARC-bounded grant");
  }
  const auto issue = mcu_->state().progress.base_cycles + arm_grant_.bus_wait;
  if (issue >= before || issue < arm_cycles_) {
    throw std::logic_error("An ARM bus access escaped its SHARC-bounded interval");
  }
  return issue;
}

bool McuStartupIo::stable_sharc_gpio_input(MemoryAccess access, std::uint64_t before) const {
  constexpr auto handshake_input = gpio_base + 0x4a;
  // The paired calendar certifies unchanged readiness levels before its cut.
  return access.address == handshake_input && access.size == sizeof(std::uint16_t) &&
         pending_sharc_pair_ && pending_sharc_pair_->window.before == before &&
         gpio_.state().banks[dsp_handshake_bank].input.known == all_gpio_inputs;
}

bool McuStartupIo::event_faulted() const noexcept {
  return fault_ && fault_->access.size == 0;
}

void McuStartupIo::pulse_timer(TimerMatches matches, unsigned int source12) {
  if (matches.timer12) { aintc_.pulse(source12); }
  if (matches.timer34) { aintc_.pulse(source12 + 1); }
}

bool McuStartupIo::interrupt_pending() const {
  const auto [fiq, irq] = aintc_.outputs();
  return fiq || irq;
}

armv5::InterruptLines McuStartupIo::interrupt_lines() const {
  const auto [fiq, irq] = aintc_.outputs();
  return {.irq = irq, .fiq = fiq};
}

std::optional<armv5::InterruptRequest>
McuStartupIo::ready_interrupt(armv5::InterruptLines lines) const {
  if (mcu_ == nullptr) { return {}; }
  const auto [irq, fiq] = lines;
  constexpr armv5::InterruptRequest fast{.kind = armv5::InterruptRequest::Kind::fiq};
  constexpr armv5::InterruptRequest normal{.kind = armv5::InterruptRequest::Kind::irq};
  if (fiq && mcu_->interrupt_ready(fast)) { return fast; }
  if (irq && mcu_->interrupt_ready(normal)) { return normal; }
  return {};
}

void McuStartupIo::publish_arm_grant(std::uint64_t core_start, std::uint64_t core_end) noexcept {
  arm_grant_ = {};
  if (core_end <= core_start || scheduler_.state().active || fault_) { return; }
  // The board clock includes EMIFA stalls that the ARM base clock does not count.
  const auto deadline = quiet_sharc_cut_ ? quiet_sharc_cut_ : next_event_cycle();
  if (core_start > arm_cycles_ ||
      (deadline && (*deadline < arm_cycles_ || *deadline - arm_cycles_ < core_end - core_start))) {
    return;
  }
  arm_grant_ = {.begin = core_start, .end = core_end, .bus_wait = arm_cycles_ - core_start};
}

bool McuStartupIo::stable_arm_read(void *owner,
                                   armv5::StableWordRead request,
                                   std::uint32_t &value) noexcept {
  const auto &board = *static_cast<McuStartupIo *>(owner);
  const auto begin = board.arm_grant_.begin;
  const auto end = board.arm_grant_.end;
  if (board.fault_ || request.first_cycle < begin || request.first_cycle >= end ||
      request.turn_cycles == 0 || request.turns == 0 ||
      request.turns > (end - request.first_cycle) / request.turn_cycles) {
    return false;
  }
  const I2c *controller = nullptr;
  if (request.address == i2c0_base + I2c::status_offset) {
    controller = &board.i2c0_;
  } else if (request.address == i2c1_base + I2c::status_offset) {
    controller = &board.i2c1_;
  }
  if (controller == nullptr) { return false; }
  const auto status = controller->stable_status();
  if (!status) { return false; }
  value = *status;
  return true;
}

bool McuStartupIo::read(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t &value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, false, value);
}

bool McuStartupIo::write(void *owner,
                         std::uint32_t address,
                         unsigned int width,
                         std::uint32_t value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, true, value);
}

bool McuStartupIo::swap(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t & /*value*/) noexcept {
  auto &board = *static_cast<McuStartupIo *>(owner);
  const MemoryAccess access{.address = address, .size = width};
  try {
    board.synchronize_sharc_access();
    if (!board.event_faulted()) {
      board.fault_ = McuIoFault{.operation = "swap", .access = access, .cause = {}};
    }
  } catch (...) {
    board.fault_ =
        McuIoFault{.operation = "swap", .access = access, .cause = std::current_exception()};
  }
  return false;
}

bool McuStartupIo::null_leaf_bus_cycle(MemoryAccess access, bool writing, std::uint32_t &value) {
  // The original singleton removal in OS 1.36 issues two null-parent accesses.
  // The A1R VM supplies the observed continuation's provisional bus response.
  constexpr std::uint32_t read_address = 0x4c;
  constexpr std::uint32_t write_address = 0x50;
  const auto address = writing ? write_address : read_address;
  if (panel_input_ != PanelStartupInput::a1r_contact_scan || mcu_ == nullptr ||
      access.address != address || access.size != sizeof(std::uint32_t)) {
    return false;
  }
  constexpr std::uint32_t read_pc = 0xc001c9a0;
  constexpr std::uint32_t write_pc = 0xc001c9b8;
  constexpr std::uint32_t tree = 0xc0307c88;
  constexpr std::uint32_t leaf = 0xc0307c8c;
  const auto registers = mcu_->registers();
  const auto pc = registers.r.back();
  if (pc != (writing ? write_pc : read_pc) || registers.r[0] != (writing ? address : 0) ||
      registers.r[7] != tree || registers.r[12] != leaf || (writing && value != 0)) {
    return false;
  }
  std::ostringstream log;
  log << "A1R VM provisional low bus " << (writing ? "write" : "read") << " at 0x" << std::hex
      << access.address << " from PC 0x" << pc << std::dec << " at board cycle " << arm_cycles_
      << " value 0";
  std::cerr << log.view() << '\n';
  value = 0;
  ++completed_;
  return true;
}

bool McuStartupIo::access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept try {
  fault_.reset();
  if (const auto before = quiet_sharc_cut_) {
    if (!writing && stable_sharc_gpio_input(access, *before)) {
      static_cast<void>(sharc_grant_access_cycle(*before));
    } else {
      synchronize_sharc_access();
    }
  }
  return !event_faulted() && access_device(access, writing, value);
} catch (...) {

  fault_ = McuIoFault{
      .operation = writing ? "write" : "read", .access = access, .cause = std::current_exception()};
  return false;
}

void McuStartupIo::publish_mcasp_clock_for_access(std::uint32_t base) {
  if (!direct_serial_ || base != mcasp1_base) { return; }
  if (const auto clock = dsp_devices_.front().application.published_mcasp_clock()) {
    mcasp1_.publish_aclkx_level(*clock);
  }
}

bool McuStartupIo::access_device(MemoryAccess access, bool writing, std::uint32_t &value) {
  const std::string_view operation = writing ? "write" : "read";
  auto *const device = std::ranges::find_if(devices_, [access](const Device &mapping) {
    return access.address >= mapping.base && access.address - mapping.base < mapping.size &&
           access.size <= mapping.size - (access.address - mapping.base);
  });
  if (device == devices_.end()) {
    if (null_leaf_bus_cycle(access, writing, value)) { return true; }
    fault_ = McuIoFault{.operation = operation, .access = access, .cause = {}};
    return false;
  }
  synchronize_time_access(device->base);
  publish_mcasp_clock_for_access(device->base);
  auto &registers = *device->registers;
  const bool uart_access = device->base == uart1_base;
  const auto *i2c = device->i2c_controller;
  const auto i2c_pending = i2c != nullptr ? i2c->pending_interrupts() : 0U;
  const bool uart_was_pending = uart_access && uart1_.receive_interrupt();
  const bool uart_was_transmitting = uart_access && uart1_.transmit_active();
  const MemoryAccess offset{.address = access.address - device->base, .size = access.size};
  const bool pwm = device->base == ehrpwm0_base;
  if (pwm || (device->base == syscfg_base && offset.address == Syscfg::cfgchip1_offset)) {
    const auto cycles = mcu_ != nullptr ? mcu_->state().progress.base_cycles : arm_cycles_;
    synchronize_pwm(cycles);
  }
  if (pwm && psc1_.ehrpwm_state() != ModuleState::enabled) {
    throw std::runtime_error("eHRPWM access while its PSC module is disabled");
  }
  // The core delivers each completed ARM bus access in program order.
  registers.begin_instruction();
  try {
    if (writing) {
      registers.write(offset, value);
      if (mcu_ != nullptr && device->yield_after_write) { mcu_->request_yield(); }
    } else {
      value = static_cast<std::uint32_t>(registers.read(offset));
    }
  } catch (...) {
    registers.abort_instruction();
    throw;
  }
  registers.commit_instruction();
  publish_device_access(device->base, writing);
  if (i2c != nullptr) {
    constexpr std::uint32_t interrupt_vector = 0x28;
    acknowledge_i2c(
        *i2c, i2c_pending, !writing && offset.address == interrupt_vector && value != 0);
  }
  if (uart_access) { publish_uart_access(uart_was_pending, uart_was_transmitting); }
  ++completed_;
  return true;
}

}
