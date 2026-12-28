// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"

#include "vi/board/audio_clock.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/midi_serial.hpp"
#include "vi/board/panel_adc.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/board/serial_eeprom.hpp"
#include "vi/board/sharc_playback.hpp"
#include "vi/board/spi_sharc_bus.hpp"
#include "vi/board/spi_sharc_link.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/mcu/edma.hpp"
#include "vi/mcu/i2c.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/mcu/psc.hpp"
#include "vi/mcu/spi.hpp"
#include "vi/mcu/timer64p.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <sstream>
#include <stdexcept>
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
constexpr auto future_sharc_counter_limit = std::numeric_limits<std::uint64_t>::max() - 256;
constexpr unsigned int first_pru_event = 7;
constexpr unsigned int midi_receive_event = 9;

bool pru_source(unsigned int source) {
  return source >= first_pru_event && source < midi_receive_event;
}

constexpr unsigned int i2c0_event = 10;
constexpr unsigned int i2c1_event = 11;
constexpr unsigned int cs3_event = 12;
constexpr unsigned int psc1_event = 13;
constexpr unsigned int uart_transmit_event = 14;
constexpr unsigned int eeprom_write_event = 15;

// Preserve the common-clock order at a tie. A completed EEPROM write precedes
// all controllers. SPI and its boot DMA precede both DSPs. They in turn issue
// before link DMA, PRUs, UART and CS3.
bool dsp_first(unsigned int source) {
  return source >= first_pru_event && source != eeprom_write_event;
}

// Candidate EMIFA timing: four asynchronous clocks per byte at SYSCLK4.
constexpr std::uint64_t cs3_word_cycles = 64;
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

McuStartupIo::McuStartupIo(PllResetCause cause,
                           PanelStartupInput panel,
                           StartupStorageInput storage)
    : spi_nor_(spi0_, storage.firmware_bundle, true, flash_id, os_bundle_flash_address),
      spi_bus_(spi0_,
               gpio_,
               std::array{SpiSharcEndpoint{.receiver = &dsp_devices_[0].spi(),
                                           .memory = &dsp_devices_[0].memory(),
                                           .wiring = transport0_select,
                                           .held_in_reset = true},
                          SpiSharcEndpoint{.receiver = &dsp_devices_[1].spi(),
                                           .memory = &dsp_devices_[1].memory(),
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
          .read_stable_word = stable_arm_read<sizeof(std::uint32_t)>,
          .read_stable_halfword = stable_arm_read<sizeof(std::uint16_t)>,
          .poll_bit = poll_gpio};
}

void McuStartupIo::bind_dsps(std::array<sharc::Core, 2> &dsps) {
  for (auto &dsp : dsp_devices_) { dsp.bind(); }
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

McuStartupIo::~McuStartupIo() = default;

void McuStartupIo::begin_playback(void *owner, PcmSink sink) {
  if (playback_ || dsps_ == nullptr || sink == nullptr || !mcasp_streaming() ||
      arm_cycles_ == std::numeric_limits<std::uint64_t>::max()) {
    throw std::logic_error("Playback requires the first ready foreground handoff");
  }
  static_cast<void>(finish_sharc_owners());
  dispatch_due_events(arm_cycles_);
  materialize_word_serial_before(arm_cycles_ + 1);
  flush_sharc_waits(arm_cycles_);
  playback_ = std::make_unique<SharcPlayback>(*this);
  if (const auto phase = dsp_devices_.front().application().dac_partial_phase()) {
    pcm_output_.synchronize_half(*phase);
    pcm_phase_known_ = true;
  }
  pcm_owner_ = owner;
  pcm_sink_ = sink;
}

std::uint64_t McuStartupIo::sharc_reference_serial_dispatches() const noexcept {
  return dsp_devices_.front().application().reference_serial_dispatches();
}

McuStartupIo::GuestInstructions McuStartupIo::playback_instructions() const {
  if (!playback_ || mcu_ == nullptr || dsps_ == nullptr) {
    throw std::logic_error("Instruction counters require active playback");
  }
  return {.arm = mcu_->state().progress.instructions,
          .dsp0 = dsps_->front().state().progress.instructions,
          .dsp1 = dsps_->back().state().progress.instructions,
          .dma_grants = playback_->dma_grants()};
}

std::uint64_t McuStartupIo::direct_serial_words() const noexcept {
  return scheduled_sport_slots();
}

std::uint64_t McuStartupIo::longest_native_interval() const noexcept {
  return longest_native_interval_;
}

void McuStartupIo::select_audio_clock(std::uint32_t sample_rate) {
  if (arm_cycles_ != 0 || audio_clock_) {
    throw std::logic_error("Select the audio clock before board execution");
  }
  audio_clock_ = application_clock(sample_rate);
}

SharcMemoryBus::CompletionTrace McuStartupIo::DmaTrace::completions() noexcept {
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

void McuStartupIo::bind_board_trace(BoardTrace trace) {
  if (arm_cycles_ != 0 || scheduler_.state().active) {
    throw std::logic_error("Bind the board trace before execution");
  }
  board_trace_ = trace;
  for (std::size_t index = 0; index < dsp_devices_.size(); ++index) {
    auto &dsp = dsp_devices_[index];
    auto &dma = dsp_dma_trace_[index];
    dma = {.sink = trace, .transport = static_cast<std::uint8_t>(index)};
    dsp.trace_boot_dma(dma.completions());
  }
}

std::optional<McuStartupIo::DspBoundary> McuStartupIo::first_issue() const noexcept {
  const auto &[left, right] = dsp_issue_;
  if (left && (!right || *left <= *right)) { return DspBoundary{.transport = 0, .cycles = *left}; }
  if (right) { return DspBoundary{.transport = 1, .cycles = *right}; }
  return {};
}

std::optional<std::uint64_t> McuStartupIo::next_event_cycle() const {
  if (playback_) {
    const auto next = scheduler_.next();
    return next ? std::min(playback_->deadline(), next->timestamp) : playback_->deadline();
  }
  auto before = link_deadline_;
  if (const auto issue = first_issue(); issue && (!before || issue->cycles < *before)) {
    before = issue->cycles;
  }
  if (const auto event = scheduler_.next(); event && (!before || event->timestamp < *before)) {
    before = event->timestamp;
  }
  return before;
}

bool McuStartupIo::word_serial_fence(unsigned int source) const noexcept {
  // CS3 publishes directly into the SHARC PDAP queue serviced by serial DMA.
  return word_serial_cursor_ && (source == psc_event || source == spi_event ||
                                 source == cs3_event || source == midi_receive_event ||
                                 (source >= first_spi_dma_event && source < first_pru_event));
}

std::optional<std::uint64_t> McuStartupIo::arm_link_publication() {
  if (playback_) { return playback_->deadline(); }
  auto before = future_sharc_counter_limit;
  if (!mcasp_word_clock_quiet(this)) {
    // The buffered word is already owned by McASP. Its next FIFO, DMA or
    // control effect can reach the ARM at the cursor, independently of DSP work.
    if (!word_serial_cursor_) { return {}; }
    before = *word_serial_cursor_;
  } else if (word_serial_cursor_ && serial_cadence_) {
    const auto &serial = dsp_devices_.front().application();
    // ARM-local events can end several grants before the next serial
    // publication. Reuse the settled divider projection only while the
    // link is unchanged and the FIFO can still hide the same word count.
    const auto words = mcasp1_.private_tdm_words();
    if (arm_word_limit_ && arm_word_limit_->cursor == *word_serial_cursor_ &&
        arm_word_limit_->private_words == words) {
      return arm_word_limit_->before;
    }
    const auto word = serial.mcasp_word_publication_in(words);
    if (!word) { return {}; }
    auto cadence = *serial_cadence_;
    const auto elapsed = cadence.advance(*word);
    if (elapsed > before - std::min(before, *word_serial_cursor_)) { return {}; }
    before = *word_serial_cursor_ + elapsed;
    arm_word_limit_ = {.cursor = *word_serial_cursor_, .private_words = words, .before = before};
  } else if (mcasp1_.tdm_released()) {
    return {};
  }
  return before;
}

namespace {
bool arm_local_source(unsigned source) {
  return pru_source(source) || source == timer_match_event || source == i2c0_event ||
         source == i2c1_event;
}

}

std::optional<std::uint64_t> McuStartupIo::arm_word_publication() {
  auto before = arm_link_publication();
  if (const auto event = scheduler_.next(); before && event) {
    before = std::min(*before, event->timestamp);
  }
  return before;
}

bool McuStartupIo::arm_owns_spi_event() const {
  const auto &transfer = spi0_.state().active;
  if (!transfer) { return false; }
  // Hold and gap belong to the ARM throughout upload and playback.
  if (transfer->stage != SpiStage::shifting) { return true; }
  if (spi_bus_.buffered_character(spi_character_started_)) { return true; }
  return !spi_character_started_ && !spi_bus_.has_route();
}

void McuStartupIo::dispatch_arm_local(std::uint64_t horizon) {
  if (scheduler_.state().active) { return; }
  // The PRUs share ARM RAM with EDMA. Timer and controller effects stay
  // ordered with the PRUs up to the first possible McASP publication.
  const auto link = arm_link_publication();
  while (link && !event_faulted()) {
    const auto event = scheduler_.next();
    if (!event || event->timestamp > horizon || event->timestamp >= *link) { return; }
    if (event->source == spi_event) {
      if (!arm_owns_spi_event()) { return; }
      const auto delay = advance_spi();
      if (event_faulted()) { return; }
      scheduler_.complete_independent(
          *event, delay ? std::optional{event->timestamp + *delay} : std::nullopt);
    } else if (arm_local_source(event->source)) {
      dispatch(*event);
    } else {
      return;
    }
  }
}

std::optional<std::uint64_t> McuStartupIo::next_arm_event_cycle() {
  arm_io_deadline_.reset();
  if (const auto word = arm_word_publication(); word && *word > arm_cycles_) {
    arm_io_deadline_ = word;
    return word;
  }
  if (sharc_owners_running()) { dispatch_due_events(arm_cycles_); }
  return next_event_cycle();
}

void McuStartupIo::queue_uart1_receive(MidiSerialTiming timing,
                                       std::span<const std::uint8_t> bytes) {
  if (scheduler_.state().active || timing.start < arm_cycles_) {
    throw std::invalid_argument("UART input requires an idle, nonpast board boundary");
  }
  const bool already_queued = midi_input_.next().has_value();
  midi_input_.enqueue(timing, bytes);
  arm_interval_ = {};
  arm_io_deadline_.reset();
  if (const auto next = midi_input_.next(); next && !already_queued) {
    scheduler_.rearm(midi_receive_event, next->completed_at);
  }
}

void McuStartupIo::bind_uart1_transmit(void *owner, Uart1TransmitSink sink) noexcept {
  uart1_transmit_owner_ = owner;
  uart1_transmit_sink_ = sink;
}

void McuStartupIo::arm_boundary(std::uint64_t cycles) {
  arm_io_deadline_.reset();
  arm_interval_ = {};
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
  if (spi_update_ != SpiUpdate::none) { schedule_spi(cycles); }
  if (event_faulted()) { return; }
  schedule_usb(cycles);
  schedule_prus(cycles);
  schedule_uart_transmit(cycles);
  schedule_i2c(cycles, i2c0_event);
  if (eeprom_) { schedule_i2c(cycles, i2c1_event); }
  if (cs3_command_.remaining_words() != 0 && !scheduler_.state().sources[cs3_event].next) {
    scheduler_.rearm(cs3_event, cycles + cs3_word_cycles);
  }
  dispatch_arm_local(cycles);
  if (event_faulted()) { return; }
  if (!playback_) { service_buffered_word(cycles); }
  const auto next_arm_effect = arm_word_publication();
  const bool overlap_arm = next_arm_effect && *next_arm_effect < future_sharc_counter_limit;
  if (next_arm_effect && *next_arm_effect > cycles) {
    if (overlap_arm && !playback_) { start_private_dma(cycles); }
    return;
  }
  dispatch_due_events(cycles, overlap_arm);
}

void McuStartupIo::service_buffered_word(std::uint64_t horizon) {
  if (word_serial_cursor_ && *word_serial_cursor_ <= horizon && word_fifo_pending() &&
      !sharc_owners_running()) {
    // The FIFO belongs to the ARM. Move its buffered word at the first
    // unshared deadline. Keep EDMA and IRQ publication in scheduler order.
    const auto at = *word_serial_cursor_;
    if (at < future_sharc_counter_limit && sharc_peer_deadline(at + 1) > at) {
      service_word_fifo();
      project_link();
    }
  }
}

void McuStartupIo::start_private_dma(std::uint64_t horizon) {
  const auto serial = link_deadline_;
  if (!word_serial_cursor_ || !serial_cadence_ || !serial || *serial > horizon ||
      *word_serial_cursor_ > horizon || sharc_owners_running()) {
    return;
  }
  const auto issue = first_issue();
  if (!issue || issue->cycles > *serial) { return; }
  const auto next = scheduler_.next();
  if (next && (next->timestamp < issue->cycles ||
               (next->timestamp == issue->cycles && !dsp_first(next->source)))) {
    return;
  }
  // Overlap ARM execution once the DSPs can exchange a complete word.
  // A launch alone only moves data into the sender's private buffer.
  const auto word = dsp_devices_.front().application().mcasp_word_publication_in(1);
  if (word && *word <= serial_cadence_->cycles_fitting(horizon - *word_serial_cursor_)) {
    static_cast<void>(run_sharc_owners(horizon, true));
  }
}

// Advance the private processors and their shared memory up to an observation.
// A controller may become pending during a private transfer (notably boot DMA).
// Re-read its deadline before granting more local time.
bool McuStartupIo::advance_dsps(std::uint64_t horizon,
                                std::optional<BoardEvent> controller,
                                bool overlap_arm) {
  const auto issue = first_issue();
  const bool link_first = link_deadline_ && (!issue || *link_deadline_ < issue->cycles);
  if (!link_first && !issue) { return false; }
  const auto at = link_first ? *link_deadline_ : issue->cycles;
  if (at > horizon ||
      (controller && (controller->timestamp < at ||
                      (controller->timestamp == at && !dsp_first(controller->source))))) {
    return false;
  }
  if (link_first) {
    auto through = horizon;
    if (issue) { through = std::min(through, issue->cycles - 1); }
    if (controller) {
      through = std::min(through, controller->timestamp == at ? at : controller->timestamp - 1);
    }
    advance_link({.start = at, .through = through});
    return true;
  }
  if (boot_polls_[issue->transport]) {
    resume_boot_poll(*issue, true);
    return true;
  }
  if (overlap_arm && arm_word_publication() > horizon) {
    start_private_dma(horizon);
    return false;
  }
  if (run_sharc_owners(horizon)) { return true; }
  materialize_word_serial_before(at);
  if (admit_sharc_pin_change(issue->transport, horizon)) { return true; }
  advance_bootstrap(*issue);
  if (!event_faulted()) { project_link(); }
  return true;
}

void McuStartupIo::dispatch_playback(std::uint64_t horizon) {
  while (!event_faulted()) {
    const auto next = scheduler_.next();
    if (!next || next->timestamp > horizon) {
      playback_->through(horizon);
      return;
    }
    auto before = next->timestamp;
    if (before != 0 && !dsp_first(next->source)) { --before; }
    playback_->through(before);
    const auto pending = scheduler_.claim();
    if (!pending) { throw std::logic_error("Playback event disappeared"); }
    dispatch(pending->event);
  }
}

void McuStartupIo::dispatch_due_events(std::uint64_t horizon, bool overlap_arm) {
  if (playback_) {
    dispatch_playback(horizon);
    return;
  }
  static_cast<void>(finish_sharc_owners());
  while (!event_faulted() && !sharc_owners_running()) {
    service_buffered_word(horizon);
    const auto next = scheduler_.next();
    if (advance_dsps(horizon, next, overlap_arm)) { continue; }
    if (sharc_owners_running() || !next || next->timestamp > horizon) { return; }
    if (resume_boot_polls(*next)) { continue; }
    const bool word_visibility = word_serial_fence(next->source);
    if (word_visibility) { materialize_word_serial_at(*next); }
    const auto pending = scheduler_.claim();
    if (!pending) { throw std::logic_error("Board event disappeared"); }
    dispatch(pending->event);
    if (!event_faulted() && word_visibility) { project_link(); }
  }
}

std::optional<std::uint64_t> McuStartupIo::cs3_write_completion() const {
  const auto first = scheduler_.state().sources[cs3_event].next;
  const auto words = cs3_command_.remaining_words();
  if (!first || words == 0) { return {}; }
  return *first + ((words - 1) * cs3_word_cycles);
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
  } else if (event.source >= first_spi_dma_event) {
    const auto transport = event.source - first_spi_dma_event;
    dsp_dma_trace_[transport].tick = event.timestamp;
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
  const auto word = cs3_command_.next_word();
  const auto offset = word ? Cs3CommandPort::port_stride * word->transport : 0U;
  try {
    if (!word) { throw std::logic_error("CS3 event has no posted word"); }
    auto &application = dsp_devices_.at(word->transport).application();
    if (!application.has_serial_dma()) {
      throw std::runtime_error("CS3 transfer precedes startup of the SHARC application DMA");
    }
    application.receive_cs3_word(word->value);
    cs3_command_.complete_word();
    const auto next = cs3_command_.remaining_words() != 0
                          ? std::optional{event.timestamp + cs3_word_cycles}
                          : std::nullopt;
    complete_event(event, next);
  } catch (...) {
    fault_ = McuIoFault{.operation = "EMIFA CS3 word",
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
      runtime.settle(event.timestamp - 1);
      runtime.invalidate();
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
  if (pru != previous) {
    for (unsigned int index = 0; index < prus_.size(); ++index) {
      scheduler_.park(first_pru_event + index);
    }
  }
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
  const auto index = event.source - first_pru_event;
  auto &pru = prus_.at(index);
  try {
    if (!pru.execute_publication(event.timestamp)) { ++periodic_.pru; }
    complete_event(event, pru.next_publication(event.timestamp + 1));
  } catch (...) {
    constexpr std::array instruction_bases{pru0_instruction_base, pru1_instruction_base};
    fault_ = McuIoFault{.operation = "PRU publication",
                        .access = {.address = instruction_bases.at(index), .size = 0},
                        .cause = std::current_exception()};
    return;
  }
  publish_pru_inputs(event.timestamp, event.source);
}

void McuStartupIo::publish_pru_inputs(std::uint64_t timestamp, unsigned int source) {
  for (unsigned int index = 0; index < prus_.size(); ++index) {
    const auto target = first_pru_event + index;
    // A lower-numbered PRU samples its old input if it precedes the producer.
    const auto through = target <= source || timestamp == 0 ? timestamp : timestamp - 1;
    auto &pru = prus_[index];
    if (const auto next = pru.publish_input(through)) {
      scheduler_.park(target);
      if (const auto deadline = pru.next_publication(*next)) {
        scheduler_.rearm(target, *deadline);
      }
    }
  }
}

void McuStartupIo::schedule_prus(std::uint64_t cycles) {
  for (unsigned int index = 0; index < prus_.size(); ++index) {
    const auto source = first_pru_event + index;
    const bool scheduled = scheduler_.state().sources[source].next.has_value();
    auto &pru = prus_[index];
    if (pru.needs_clock() && !pru.parked()) {
      if (!scheduled) {
        if (const auto deadline = pru.next_publication(cycles + 1)) {
          scheduler_.rearm(source, *deadline);
        }
      }
    } else if (scheduled) {
      scheduler_.park(source);
    }
  }
}

void McuStartupIo::advance_bootstrap(DspBoundary boundary) {
  const auto [transport, cycles] = boundary;
  auto &dsp = dsp_devices_.at(transport);
  auto &core = dsps_->at(transport);
  const auto following_input = sharc_input_deadline(sharc_peer_deadline(arm_cycles_ + 1));
  const auto interval = following_input > cycles ? following_input - cycles : std::uint64_t{1};
  const auto &cadence = dsp.cadence();
  const auto owner_clocks = cadence ? 1 + cadence->cycles_fitting(interval - 1) : interval;
  SharcExecution::Effect grant{.core = core,
                               .transport = transport,
                               .released = sharc_release_level(transport),
                               .deadline_distance = owner_clocks,
                               .audio_clock = audio_clock_,
                               .inputs_published = sharc_application_inputs_published(transport)};
  const bool flag0_changed = board_trace_.observe != nullptr &&
                             grant.released != ((core.state().registers.flags & flag0_sample) != 0);
  try {
    dsp.publish_effect(grant);
  } catch (...) {
    if (grant.ready) { publish_sharc_ready(boundary, *grant.ready); }
    throw;
  }
  trace_sharc_release(boundary, flag0_changed ? std::optional{grant.released} : std::nullopt);
  if (!grant.ready) { throw std::logic_error("SHARC owner did not publish its FLAG sample"); }
  publish_sharc_ready(boundary, *grant.ready);
  const auto following_at = cycles + grant.elapsed;
  const auto following = project_boot_poll({.transport = transport, .cycles = following_at}, grant);
  dsp_issue_[transport] = grant.runnable ? std::optional{following} : std::nullopt;
  if (grant.deferred_flag_poll) {
    ++handoffs_.deferred;
  } else {
    ++handoffs_.bootstrap;
  }
  // DSP writes can enable an already buffered receive group on a quiet bus.
  publish_spi_events({.transport = transport, .cycles = following_at});
  if (transport == 0 && !link_deadline_ && dsp.application().serial_clock_running()) {
    link_deadline_ = cycles;
  }
}

bool McuStartupIo::boot_poll_input(BoardEvent event, unsigned transport) const {
  const auto source = event.source;
  // The owner only reads FLAG0. A GPIO change, serial start or a routed
  // receiver event can invalidate its proof. Other receivers have their
  // own SPI buffers and no serial DMA is active during this wait.
  if (source == spi_event) { return !spi_bus_.has_route() || spi_bus_.routed(transport); }
  return source == psc_event || source == first_spi_dma_event + transport;
}

std::uint64_t McuStartupIo::project_boot_poll(DspBoundary boundary,
                                              const SharcExecution::Effect &effect) {
  if (!effect.deferred_flag_poll || word_serial_cursor_) { return boundary.cycles; }
  // Reserve headroom for a final taken-branch refill in the 32-bit grant.
  constexpr auto maximum = std::numeric_limits<std::uint32_t>::max() - 256U;
  if (boundary.cycles >= future_sharc_counter_limit - maximum) { return boundary.cycles; }
  auto deadline = boundary.cycles + maximum;
  for (const auto &event : scheduler_.pending()) {
    if (event.timestamp >= deadline) { break; }
    if (boot_poll_input(event, boundary.transport)) {
      deadline = event.timestamp;
      break;
    }
  }
  if (deadline <= boundary.cycles) { return boundary.cycles; }
  auto prospective = effect;
  prospective.deadline_distance = deadline - boundary.cycles;
  if (!dsp_devices_.at(boundary.transport).can_defer_flag_poll(prospective)) {
    return boundary.cycles;
  }
  // Leave the poll at its last proven issue. The next board input or an
  // earlier GPIO write materializes the wait against the old FLAG level.
  boot_polls_.at(boundary.transport) =
      BootPoll{.next_issue = boundary.cycles, .deadline = deadline};
  return deadline;
}

bool McuStartupIo::resume_boot_polls(BoardEvent event) {
  bool resumed = false;
  const bool include =
      dsp_first(event.source) && event.timestamp != std::numeric_limits<std::uint64_t>::max();
  for (unsigned int index = 0; index < boot_polls_.size(); ++index) {
    if (!boot_polls_[index] || !boot_poll_input(event, index)) { continue; }
    resume_boot_poll(
        {.transport = index, .cycles = event.timestamp + static_cast<unsigned int>(include)}, true);
    resumed = true;
  }
  return resumed;
}

void McuStartupIo::resume_boot_poll(DspBoundary boundary, bool schedule) {
  const auto [transport, before] = boundary;
  const auto pending = std::exchange(boot_polls_.at(transport), std::nullopt);
  if (!pending) { return; }
  auto next = pending->next_issue;
  const auto cutoff = std::min(before, pending->deadline);
  if (cutoff > next) {
    SharcExecution::Effect effect{.core = dsps_->at(transport),
                                  .transport = transport,
                                  .released = sharc_release_level(transport),
                                  .deadline_distance = cutoff - next,
                                  .audio_clock = audio_clock_,
                                  .inputs_published =
                                      sharc_application_inputs_published(transport)};
    if (!dsp_devices_.at(transport).defer_flag_poll(effect)) {
      throw std::logic_error("SHARC deferred setup poll crossed its qualified deadline");
    }
    next += effect.elapsed;
  }
  if (schedule) { dsp_issue_[transport] = next; }
}

void McuStartupIo::service_word_fifo() {
  mcasp1_.service_serial_fifos();
  if (!mcasp1_.dma_requested(false) && !mcasp1_.dma_requested(true) &&
      mcasp1_.interrupt_pending() == mcasp_irq_) {
    return;
  }
  // An isolated FIFO deadline belongs to the ARM. Publish its EDMA frame
  // and interrupt directly when neither DSP supplies a word at this time.
  // A shared deadline stays with the ordered link publication.
  const auto &[first, second] = dsp_devices_;
  if (!scheduler_.state().active && mcasp_word_clock_quiet(this) &&
      first.application().quiet_link_clocks(second.application(), serial_peer(), 1) != 0) {
    service_mcasp();
  } else {
    mcasp_service_due_ = true;
  }
}

bool McuStartupIo::publish_dma_span(std::uint32_t clocks, std::uint64_t &timestamp) {
  if (!serial_cadence_) { throw std::logic_error("Missing SHARC word cadence"); }
  auto &[first, second] = dsp_devices_;
  auto &left = first.application();
  auto &right = second.application();
  std::uint32_t elapsed{};
  // Private stores are already visible to the owning DMA. Visit only
  // outstanding RAM requests and traced completions, in timestamp order.
  while (elapsed < clocks) {
    const auto idle = left.advance_dma_prefix(right, clocks - elapsed);
    elapsed += idle;
    timestamp += serial_cadence_->advance(idle);
    if (elapsed == clocks) { break; }
    if (board_trace_.observe != nullptr) {
      for (auto &dma : dsp_dma_trace_) { dma.tick = timestamp; }
    }
    left.advance_paired_dma(right);
    ++elapsed;
    if (first.spi().state().interrupt_pending || second.spi().state().interrupt_pending) {
      left.advance_quiet_link(right, elapsed);
      return false;
    }
    timestamp += serial_cadence_->advance(1);
  }
  left.advance_quiet_link(right, elapsed);
  return true;
}

bool McuStartupIo::word_fifo_pending() const {
  return mcasp1_.tdm_released() && mcasp1_.serial_fifo_service_pending() &&
         !mcasp1_.serial_control_wait() && !mcasp_service_due_;
}

bool McuStartupIo::publish_word(std::uint64_t timestamp) {
  auto &[first, second] = dsp_devices_;
  if (board_trace_.observe != nullptr) {
    for (auto &dma : dsp_dma_trace_) { dma.tick = timestamp; }
  }
  first.application().advance_word_serial(second.application(), serial_peer(), timestamp);
  if (mcasp_service_due_) { service_mcasp(); }
  return first.spi().state().interrupt_pending || second.spi().state().interrupt_pending;
}

void McuStartupIo::publish_link_interval(LinkInterval window) {
  const auto [start, through] = window;
  auto &[first, second] = dsp_devices_;
  auto &left = first.application();
  auto &right = second.application();
  const auto host = serial_peer();
  auto timestamp = start;
  if (!serial_cadence_) {
    serial_cadence_.emplace(audio_clock_.value_or(SharcClockRatio{.numerator = 1}));
  }
  auto &cadence = *serial_cadence_;
  bool interrupt = false;
  while (timestamp <= through) {
    if (timestamp != start && word_fifo_pending()) { service_word_fifo(); }
    constexpr auto max_span = std::numeric_limits<std::uint32_t>::max();
    const auto available = cadence.cycles_fitting(through - timestamp);
    const auto limit =
        1U + static_cast<std::uint32_t>(std::min<std::uint64_t>(available, max_span - 1));
    const auto quiet = mcasp_service_due_ ? std::nullopt : left.next_word_in(right, host, limit);
    if (quiet && *quiet != 0) {
      interrupt = !publish_dma_span(*quiet, timestamp);
      if (interrupt) { break; }
      continue;
    }
    // Recheck both processor inputs before crossing a change of controls.
    if (!quiet && timestamp != start) { break; }
    interrupt = publish_word(timestamp);
    if (interrupt) { break; }
    timestamp += cadence.advance(1);
    if (!quiet || mcasp_service_due_) { break; }
  }
  word_serial_cursor_ = interrupt ? timestamp + cadence.advance(1) : timestamp;
  project_link();
  if (!interrupt) { return; }
  for (unsigned transport = 0; transport < dsp_devices_.size(); ++transport) {
    publish_spi_events({.transport = transport, .cycles = timestamp});
  }
}

void McuStartupIo::advance_link(LinkInterval window) try {
  const auto start = window.start;
  materialize_word_serial_before(start);
  if (word_serial_cursor_ && *word_serial_cursor_ != start) {
    throw std::logic_error("The direct serial cursor is not at its publication time");
  }
  ++handoffs_.link_intervals;
  auto &[first, second] = dsp_devices_;
  if (!first.application().has_serial_dma()) {
    flush_sharc_waits(start);
    const auto &sources = scheduler_.state().sources;
    for (unsigned int transport = 0; transport < dsp_devices_.size(); ++transport) {
      if (sources[first_spi_dma_event + transport].next) {
        throw std::logic_error("SHARC serial clock started with boot DMA still scheduled");
      }
    }
    for (std::size_t index = 0; index < dsp_devices_.size(); ++index) {
      auto &dsp = dsp_devices_[index];
      auto &dma = dsp_dma_trace_[index];
      dma.kind = BoardTraceKind::application_dma;
      dsp.start_serial_dma(dma.completions());
    }
  }
  publish_link_interval(window);
} catch (...) {

  fault_ = McuIoFault{
      .operation = "SHARC serial event", .access = {.size = 0}, .cause = std::current_exception()};
}

std::uint64_t McuStartupIo::word_serial_deadline() {
  if (!word_serial_cursor_ || !serial_cadence_) {
    throw std::logic_error("The direct serial owner has no time cursor");
  }
  auto cadence = *serial_cadence_;
  const auto remaining = std::numeric_limits<std::uint64_t>::max() - *word_serial_cursor_;
  const auto projection = static_cast<std::uint32_t>(std::min<std::uint64_t>(
      std::numeric_limits<std::uint32_t>::max(), cadence.cycles_fitting(remaining)));
  const auto &[first, second] = dsp_devices_;
  const auto clocks =
      first.application().quiet_word_serial_clocks(second.application(), serial_peer(), projection);
  return *word_serial_cursor_ + cadence.advance(clocks);
}

void McuStartupIo::materialize_word_serial_before(std::uint64_t before) {
  if (!word_serial_cursor_ || before == 0) { return; }
  if (playback_) {
    playback_->through(before - 1);
    return;
  }
  const auto deadline = link_deadline_;
  if (!deadline || !serial_cadence_) {
    throw std::logic_error("The direct serial owner lost its publication time");
  }
  const auto cut = std::min(before, *deadline);
  if (cut <= *word_serial_cursor_) { return; }
  auto cadence = *serial_cadence_;
  const auto count = 1 + cadence.cycles_fitting(cut - *word_serial_cursor_ - 1);
  auto &[first, second] = dsp_devices_;
  if (board_trace_.observe != nullptr && std::in_range<std::uint32_t>(count) &&
      (first.application().dma_publication_pending() ||
       second.application().dma_publication_pending())) {
    const auto clocks = static_cast<std::uint32_t>(count);
    auto &left = first.application();
    auto &right = second.application();
    if (left.quiet_word_serial_clocks(right, serial_peer(), clocks) != clocks) {
      throw std::logic_error("SHARC DMA trace crossed an outstanding transfer");
    }
    std::uint32_t elapsed{};
    while (elapsed < clocks) {
      elapsed += left.advance_dma_prefix(right, clocks - elapsed);
      if (elapsed == clocks) { break; }
      auto phase = cadence;
      const auto at = *word_serial_cursor_ + phase.advance(elapsed);
      for (auto &dma : dsp_dma_trace_) { dma.tick = at; }
      left.advance_paired_dma(right);
      ++elapsed;
    }
    left.advance_quiet_link(right, clocks);
  } else if (!std::in_range<std::uint32_t>(count) ||
             !first.application().advance_quiet_words(
                 second.application(), serial_peer(), static_cast<std::uint32_t>(count))) {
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

void McuStartupIo::materialize_word_serial_at(BoardEvent event) {
  const bool include_time =
      dsp_first(event.source) && event.timestamp < std::numeric_limits<std::uint64_t>::max();
  materialize_word_serial_before(event.timestamp + static_cast<unsigned int>(include_time));
}

void McuStartupIo::project_link() {
  if (playback_) {
    playback_->project();
    return;
  }
  arm_word_limit_.reset();
  if (word_serial_cursor_) { link_deadline_ = word_serial_deadline(); }
}

bool McuStartupIo::admit_sharc_pin_change(unsigned int transport, std::uint64_t horizon) {
  if (!word_serial_cursor_) { return false; }
  const SharcPins pins{.release = pending_sharc_release(transport),
                       .ready = pending_sharc_ready(transport)};
  if (pins.release.has_value() == pins.ready.has_value() ||
      !run_sharc_owners(horizon, false, transport, pins)) {
    return false;
  }
  if (!event_faulted()) { project_link(); }
  return true;
}

std::optional<bool> McuStartupIo::pending_sharc_ready(unsigned int transport) const {
  const auto &core = dsps_->at(transport);
  const auto flags = core.flag_outputs();
  const auto ready = (flags & (flag1_output | flag1_high)) == (flag1_output | flag1_high);
  const auto ready_pin = static_cast<std::uint16_t>(1U << ((transport * 2) + 1));
  const auto published = gpio_.state().banks[dsp_handshake_bank].input.value;
  if (ready != ((published & ready_pin) != 0)) { return ready; }
  return {};
}

std::optional<bool> McuStartupIo::pending_sharc_release(unsigned int transport) const {
  const auto &core = dsps_->at(transport);
  const auto released = sharc_release_level(transport);
  if (released != ((core.state().registers.flags & flag0_sample) != 0)) { return released; }
  return {};
}

bool McuStartupIo::sharc_pins_admitted(unsigned int transport, SharcPins pins) const {
  return pending_sharc_release(transport) == pins.release &&
         pending_sharc_ready(transport) == pins.ready;
}

bool McuStartupIo::sharc_application_inputs_published(unsigned int transport) const {
  return sharc_pins_admitted(transport, {});
}

namespace {
std::uint64_t cs3_deadline(const Cs3CommandPort &port,
                           unsigned receiver,
                           std::uint64_t first,
                           std::uint64_t before) {
  const auto word = port.next_word();
  if (!word || word->transport == receiver) { return first; }
  // One ARM store can also post a word to the other port.
  return port.remaining_words() > 1 && before - first > cs3_word_cycles ? first + cs3_word_cycles
                                                                        : before;
}
}

std::uint64_t McuStartupIo::sharc_peer_deadline(std::uint64_t before,
                                                bool private_execution,
                                                std::optional<unsigned> receiver) const {
  for (const auto &event : scheduler_.pending()) {
    if (event.timestamp >= before) { break; }
    const auto index = event.source;
    // ARM-local events stay ordered on the ARM thread. A private SHARC
    // interval ends when an input can reach either DSP.
    if (private_execution && word_serial_cursor_ && !word_serial_fence(index)) { continue; }
    const auto at = event.timestamp;
    if (receiver && word_serial_cursor_) {
      // GPIO selects stay fixed through the published ARM interval. Only
      // the selected receiver can observe this SPI character.
      if (index == spi_event && !spi_bus_.routed(*receiver)) { continue; }
      const bool cs3 = index == cs3_event;
      const auto deadline = cs3 ? cs3_deadline(cs3_command_, *receiver, at, before) : at;
      // A private issue still precedes a simultaneous word or UART byte.
      const bool tied_issue = (cs3 || index == midi_receive_event) && dsp_first(index);
      before = deadline + static_cast<unsigned int>(deadline < before && tied_issue);
      continue;
    }
    before = at;
  }
  return before;
}

std::uint64_t McuStartupIo::sharc_input_deadline(std::uint64_t before) const {
  // Both SHARC owners precede the serial DMA publication at equal timestamps.
  // Include the last private issue in the native interval. DMA observes its
  // committed SRAM writes when the workers join.
  const auto serial = link_deadline_;
  if (serial && *serial < before) { return *serial + 1; }
  return before;
}

SharcApplicationIo::OwnerSpans McuStartupIo::sharc_owner_spans(std::uint64_t before,
                                                               std::uint64_t peer) {
  SharcApplicationIo::OwnerSpans link{};
  exchange_.reset();
  if (before < peer && word_serial_cursor_ && serial_cadence_ && *word_serial_cursor_ < peer &&
      !mcasp_service_due_) {
    // Include the DMA slot at the cursor. The first excluded slot can fall
    // after the peer deadline when the serial and core phases differ.
    const auto projection = 1 + serial_cadence_->cycles_fitting(peer - *word_serial_cursor_ - 1);
    if (std::in_range<std::uint32_t>(projection)) {
      const auto &[first, second] = dsp_devices_;
      link = first.application().owner_spans(second.application(),
                                             serial_peer(),
                                             static_cast<std::uint32_t>(projection),
                                             mcasp1_.buffered_tdm_word(),
                                             &exchange_);
    }
  }
  return link;
}

void McuStartupIo::close_absent_senders() noexcept {
  if (exchange_.size() == 0) { return; }
  for (unsigned index = 0; index < running_sharc_.size(); ++index) {
    if (!running_sharc_[index]) { exchange_.close(index); }
  }
}

namespace {
struct OwnerTiming {
  DspCadence cadence;
  std::uint64_t start;
  DspCadence serial;
  std::uint64_t cursor;
  std::uint64_t peer;
};

void extend_owner_dma(SharcExecution::Interval &interval,
                      const SharcApplicationIo::OwnerSpan &link,
                      SharcWordExchange *exchange,
                      const OwnerTiming &timing) {
  if (link.limit == 0) { return; }
  auto serial = timing.serial;
  const auto word =
      timing.cursor + serial.advance(exchange != nullptr ? exchange->limit() : link.limit);
  // A core issues before same-time DMA, but peer publication is exclusive.
  const auto through = std::min(word, timing.peer - 1);
  if (through < timing.start) { return; }
  const auto clocks = 1 + timing.cadence.cycles_fitting(through - timing.start);
  if (clocks > interval.clocks && std::in_range<std::uint32_t>(clocks)) {
    interval.dma = {.cadence = timing.serial,
                    .cursor = timing.cursor,
                    .start = timing.start,
                    .link = link,
                    .clocks = static_cast<std::uint32_t>(clocks),
                    .exchange = exchange};
  }
}
}

bool McuStartupIo::run_sharc_owners(std::uint64_t horizon,
                                    bool overlap_arm,
                                    std::optional<unsigned> producer,
                                    SharcPins pins) try {
  if (dsps_ == nullptr || horizon >= future_sharc_counter_limit) { return false; }
  const auto peer = sharc_peer_deadline(horizon + 1, true);
  const auto before = sharc_input_deadline(peer);
  const auto links = sharc_owner_spans(before, peer);
  auto *exchange = exchange_.size() != 0 && !producer ? &exchange_ : nullptr;
  for (unsigned int index = 0; index < dsp_devices_.size(); ++index) {
    auto &dsp = dsp_devices_[index];
    const auto start = dsp_issue_[index];
    const auto cadence = dsp.cadence();
    // Keep paired DMA within the common window. Beyond it an independent
    // core may issue only up to the next serial or addressed input.
    const auto input = before == peer && peer <= horizon && !producer
                           ? sharc_input_deadline(sharc_peer_deadline(horizon + 1, true, index))
                           : before;
    if (producer.value_or(index) != index || !start || *start >= input || !cadence) { continue; }
    if (!sharc_pins_admitted(index, pins)) { continue; }
    const auto limit = 1 + cadence->cycles_fitting(input - *start - 1);
    if (!std::in_range<std::uint32_t>(limit)) { continue; }
    SharcExecution::Interval interval{.core = dsps_->at(index),
                                      .transport = index,
                                      .clocks = static_cast<std::uint32_t>(limit),
                                      .release = pins.release};
    if (serial_cadence_ && word_serial_cursor_) {
      extend_owner_dma(interval,
                       links.at(index),
                       exchange,
                       {.cadence = *cadence,
                        .start = *start,
                        .serial = *serial_cadence_,
                        .cursor = *word_serial_cursor_,
                        .peer = peer});
    }
    start_sharc_owner({.dsp = &dsp,
                       .transport = index,
                       .start = *start,
                       .cadence = *cadence,
                       .release = pins.release},
                      interval,
                      exchange,
                      pins.ready);
  }
  close_absent_senders();
  if (overlap_arm && word_serial_cursor_ && sharc_owners_running()) { return true; }
  return finish_sharc_owners();
} catch (...) {

  const auto cause = std::current_exception();
  close_absent_senders();
  drain_sharc_owners();
  fault_ =
      McuIoFault{.operation = "SHARC owner publication", .access = {.size = 0}, .cause = cause};
  return true;
}

void McuStartupIo::start_sharc_owner(NativeWork work,
                                     const SharcExecution::Interval &interval,
                                     SharcWordExchange *exchange,
                                     std::optional<bool> ready) {
  if (exchange != nullptr && !interval.dma) { exchange->close(work.transport); }
  if (!work.dsp->start(interval)) { return; }
  running_sharc_[work.transport] = work;
  // The output belongs to the preceding interval. Publish it at
  // the current issue before the board observes any new DMA work.
  if (ready) { publish_sharc_ready({.transport = work.transport, .cycles = work.start}, *ready); }
}

bool McuStartupIo::sharc_owners_running() const noexcept {
  return std::ranges::any_of(running_sharc_, [](const auto &local) { return local.has_value(); });
}

bool McuStartupIo::finish_sharc_owners() {
  bool progressed = false;
  bool reschedule_dma = false;
  std::exception_ptr fault;
  for (auto &running : running_sharc_) {
    const auto work = std::exchange(running, {});
    if (!work) { continue; }
    try {
      const auto [elapsed, parked, dma_events, transmits, completions, exchanged] =
          work->dsp->finish();
      trace_sharc_release({.transport = work->transport, .cycles = work->start}, work->release);
      handoffs_.direct_words += exchanged;
      handoffs_.local_completions += completions;
      handoffs_.local_transmits += transmits;
      handoffs_.local_dma += dma_events;
      reschedule_dma |= dma_events != 0;
      if (parked) {
        ++handoffs_.parked;
      } else {
        ++handoffs_.native;
        if (work->arm_continued) { ++handoffs_.arm_continued; }
        if (elapsed == 1) { ++handoffs_.single; }
        handoffs_.clocks += elapsed;
      }
      if (elapsed == 0) {
        ++handoffs_.empty;
        continue;
      }
      auto cadence = work->cadence;
      const auto timestamp = work->start + cadence.advance(elapsed);
      work->dsp->cadence() = cadence;
      dsp_issue_[work->transport] = timestamp;
      longest_native_interval_ = std::max(longest_native_interval_, std::uint64_t{elapsed});
      progressed = true;
    } catch (...) {
      if (!fault) { fault = std::current_exception(); }
    }
  }
  if (fault) { std::rethrow_exception(fault); }
  if (reschedule_dma) { project_link(); }
  return progressed;
}

void McuStartupIo::flush_sharc_waits(std::uint64_t through) {
  if (dsps_ != nullptr) {
    for (unsigned int index = 0; index < dsp_devices_.size(); ++index) {
      const auto include = through != std::numeric_limits<std::uint64_t>::max();
      resume_boot_poll({.transport = index, .cycles = through + static_cast<unsigned int>(include)},
                       !event_faulted());
      dsp_devices_[index].flush_wait(dsps_->at(index));
    }
  }
}

void McuStartupIo::drain_sharc_owners() noexcept try {
  static_cast<void>(finish_sharc_owners());
  flush_sharc_waits(arm_cycles_);
} catch (...) {

  if (!fault_) {
    fault_ = McuIoFault{.operation = "SHARC owner retirement",
                        .access = {.size = 0},
                        .cause = std::current_exception()};
  }
}

SharcApplicationIo::WordPeer McuStartupIo::serial_peer() noexcept {
  return {.owner = this,
          .observe_dac_word = pcm_sink_ != nullptr ? observe_dac_word : nullptr,
          .mcasp_clock = advance_mcasp_word_clock,
          .mcasp_word_start = start_mcasp_word,
          .mcasp_word_finish = finish_mcasp_word,
          .mcasp_quiet = mcasp_word_clock_quiet,
          .mcasp_waiting_for_rise = mcasp_waiting_for_rise,
          .buffered_host = [](const void *context, unsigned ahead) {
            return static_cast<const McuStartupIo *>(context)->mcasp1_.buffered_tdm_word(ahead);
          }};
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

bool McuStartupIo::mcasp_waiting_for_rise(const void *owner) {
  const auto &board = *static_cast<const McuStartupIo *>(owner);
  const auto &mcasp = board.mcasp1_;
  const auto wait = mcasp.serial_control_wait();
  return !board.mcasp_service_due_ && !mcasp.serial_fifo_service_pending() && wait &&
         wait->rising_edges != 0;
}

void McuStartupIo::observe_dac_word(void *owner,
                                    const SharcStereoWordEvent &word,
                                    std::uint64_t timestamp) noexcept {
  auto &board = *static_cast<McuStartupIo *>(owner);
  switch (word.stage) {
    case SharcStereoWordEvent::Stage::synchronize:
      board.pcm_output_.synchronize_half(word.high);
      break;
    case SharcStereoWordEvent::Stage::start:
      if (!board.pcm_phase_known_) {
        board.pcm_output_.synchronize_half(word.high);
        board.pcm_phase_known_ = true;
        break;
      }
      if (const auto frame = board.pcm_output_.begin_half(word.high)) {
        board.publish_pcm(*frame, timestamp);
      }
      break;
    case SharcStereoWordEvent::Stage::complete:
      board.pcm_output_.complete_half(word.high, {.words = word.words, .completed_at = timestamp});
      break;
    default: std::terminate();
  }
}

void McuStartupIo::publish_pcm(const PcmOutputFrame &frame,
                               std::uint64_t timestamp) const noexcept {
  board_trace_.emit({.tick = timestamp,
                     .value = frame.low.completed_at,
                     .address = 0,
                     .kind = BoardTraceKind::dac_delivery});
  pcm_sink_(pcm_owner_, frame);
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

void McuStartupIo::publish_sharc_ready(DspBoundary boundary, bool ready) {
  const auto [transport, cycles] = boundary;
  const auto readiness = static_cast<std::uint16_t>(1U << ((transport * 2) + 1));
  auto input = gpio_.state().banks[dsp_handshake_bank].input;
  if (ready != ((input.value & readiness) != 0)) {
    input.value = static_cast<std::uint16_t>((input.value & ~readiness) | (ready ? readiness : 0U));
    gpio_.sample(dsp_handshake_bank, input);
    board_trace_.emit({.tick = cycles,
                       .value = static_cast<std::uint64_t>(ready),
                       .address = 1,
                       .kind = BoardTraceKind::flag,
                       .transport = static_cast<std::uint8_t>(transport)});
  }
}

void McuStartupIo::trace_sharc_release(DspBoundary boundary,
                                       std::optional<bool> released) const noexcept {
  if (!released) { return; }
  board_trace_.emit({.tick = boundary.cycles,
                     .value = static_cast<std::uint64_t>(*released),
                     .address = 0,
                     .kind = BoardTraceKind::flag,
                     .transport = static_cast<std::uint8_t>(boundary.transport)});
}

void McuStartupIo::complete_event(BoardEvent event, std::optional<std::uint64_t> following) {
  if (!scheduler_.state().active && arm_local_source(event.source)) {
    scheduler_.complete_independent(event, following);
    return;
  }
  scheduler_.retire(event);
  scheduler_.complete(event, following);
  if (event.source == psc_event) {
    spi_update_ = SpiUpdate::routing;
    schedule_spi(event.timestamp);
  } else if (event.source == spi_event) {
    for (unsigned int transport = 0; transport < dsp_devices_.size(); ++transport) {
      publish_spi_events({.transport = transport, .cycles = event.timestamp});
    }
  } else if (event.source >= first_spi_dma_event && event.source < first_pru_event) {
    publish_spi_events(
        {.transport = event.source - first_spi_dma_event, .cycles = event.timestamp});
  }
}

void McuStartupIo::publish_spi_events(DspBoundary boundary) {
  const auto [transport, cycles] = boundary;
  auto &dsp = dsp_devices_.at(transport);
  const auto dma = first_spi_dma_event + transport;
  if (!dsp.application().has_serial_dma() && !scheduler_.state().sources[dma].next &&
      dsp.spi().dma_word_request()) {
    scheduler_.rearm(dma, cycles + spi_dma_period);
  }
  if (dsps_ == nullptr || !dsp.spi().state().interrupt_pending) { return; }
  auto &issue = dsp_issue_[transport];
  if (!dsp.startup().started()) {
    if (!issue) { issue = cycles + 1; }
    return;
  }
  const bool wake = dsp.publish_spi(dsps_->at(transport), !issue);
  ++handoffs_.spi;
  if (wake) { issue = cycles + 1; }
  dsp.spi().acknowledge_interrupt();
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
  const auto update = std::exchange(spi_update_, SpiUpdate::none);
  if (update == SpiUpdate::routing) {
    const auto reset = gpio_.drives()[dsp_reset_bank];
    const bool released = (reset.enabled & reset.high & dsp_reset_signal) != 0;
    if (released && !dsp_reset_released_) {
      for (auto &dsp : dsp_devices_) { spi_bus_.release_receiver(dsp.spi()); }
      dsp_reset_released_ = true;
    } else if (!released && dsp_reset_released_) {
      throw std::runtime_error("SHARC reset reasserted during the boot receive sequence");
    }
  }
  const auto delay = spi0_.next_event();
  const auto scheduled = scheduler_.state().sources[spi_event].next;
  if (!delay) {
    if (scheduled) { scheduler_.park(spi_event); }
    spi_character_started_ = false;
  }
  // Only GPIO selects a DSP. Controller writes can change the flash
  // selection and schedule a character while the DSP owns its SPI state.
  if (spi_character_started_) {
    if (update == SpiUpdate::routing) {
      spi_bus_.check_character_selects();
    } else if (spi_nor_.chip_selected() != spi_nor_.selected()) {
      throw std::runtime_error("N25Q032 select changed during a character");
    }
  } else if (spi_nor_.selected() || dsp_reset_released_ || delay) {
    if (update == SpiUpdate::routing) {
      spi_bus_.observe_character_selects();
    } else {
      spi_nor_.select_character_endpoint();
    }
  }
  if (delay && !scheduled) {
    // The setup deadline precedes the character's receive deadline.
    scheduler_.rearm(spi_event, cycles + *delay);
  }
} catch (...) {

  fault_ = McuIoFault{.operation = "SPI route update",
                      .access = {.address = spi0_base, .size = 0},
                      .cause = std::current_exception()};
}

void McuStartupIo::publish_device_access(std::uint32_t base, bool writing) {
  // The serial event reschedules itself. ARM changes to SPI registers or
  // GPIO outputs are the other inputs to its deadline.
  if (writing && base == gpio_base) { spi_update_ = SpiUpdate::routing; }
  if (writing && base == spi0_base && spi_update_ == SpiUpdate::none) {
    spi_update_ = SpiUpdate::controller;
  }
  if (writing && (base == mcasp1_base || base == edma_base)) {
    mcasp_service_due_ = true;
    project_link();
    if (word_serial_cursor_ && mcu_ != nullptr) { mcu_->request_yield(); }
  }
  if (writing && (base == timer0_base || base == timer1_base)) { schedule_timer_match(); }
  if (writing && base == pruss_base) { publish_pru_inputs(arm_access_cycle(), midi_receive_event); }
  if (writing && (base == pru0_control_base || base == pru1_control_base)) {
    const auto index = base == pru0_control_base ? 0U : 1U;
    prus_[index].invalidate();
    scheduler_.park(first_pru_event + index);
  }
}

bool McuStartupIo::advance_spi_dma(unsigned int transport) try {
  auto &dsp = dsp_devices_.at(transport);
  if (dsps_ != nullptr) { dsp.flush_wait(dsps_->at(transport)); }
  return dsp.transfer_boot_word();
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
        spi_nor_.select_character_endpoint();
      } else {
        spi0_.advance_character_boundary();
        // The controller drives flash selection. SHARC selects belong to GPIO.
        spi_nor_.select_character_endpoint();
      }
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
  return mcu_ == nullptr || arm_interval_.end <= arm_interval_.begin
             ? arm_cycles_
             : mcu_->state().progress.base_cycles + arm_interval_.bus_wait;
}

void McuStartupIo::synchronize_time_access(std::uint32_t base, bool writing) {
  if (base == timer0_base || base == timer1_base) { age_timers_through(arm_access_cycle()); }
  if (base == mcasp1_base || base == edma_base) {
    arm_word_limit_.reset();
    materialize_word_serial_before(arm_access_cycle() + 1);
  }
  if (base == pru0_control_base || base == pru1_control_base) {
    prus_[base == pru0_control_base ? 0 : 1].settle(arm_access_cycle());
  }
  if ((base == gpio_base && writing) || base == mcasp1_base) {
    const auto issue = arm_access_cycle();
    const auto include = issue != std::numeric_limits<std::uint64_t>::max();
    for (unsigned int index = 0; index < boot_polls_.size(); ++index) {
      resume_boot_poll({.transport = index, .cycles = issue + static_cast<unsigned int>(include)},
                       true);
    }
  }
}

void McuStartupIo::synchronize_arm_access(std::uint32_t base) {
  const auto before = std::exchange(arm_io_deadline_, {});
  if (!before) { return; }
  const auto issue = arm_io_issue_cycle(*before);
  arm_cycles_ = issue;
  // The ARM interval ends at the next timer, controller, interrupt or McASP
  // publication. Local register accesses can retire independently within it.
  // SPI and CS3 writes enqueue data on the ARM. Their scheduled transfers
  // publish it to the DSP. A GPIO change still joins the selected receivers.
  const bool local = base == spi0_base || base == cs3_command_base || base == aintc_base ||
                     base == timer0_base || base == timer1_base || base == i2c0_base ||
                     base == i2c1_base;
  if (!local) { dispatch_due_events(issue); }
  mcu_->request_yield();
}

std::uint64_t McuStartupIo::arm_io_issue_cycle(std::uint64_t before) const {
  if (mcu_ == nullptr || arm_interval_.end <= arm_interval_.begin) {
    throw std::logic_error("An ARM bus access needs a published SHARC-bounded grant");
  }
  const auto issue = mcu_->state().progress.base_cycles + arm_interval_.bus_wait;
  if (issue >= before || issue < arm_cycles_) {
    throw std::logic_error("An ARM bus access escaped its SHARC-bounded interval");
  }
  return issue;
}

std::optional<std::uint32_t>
McuStartupIo::stable_controller_status(MemoryAccess access) const noexcept {
  if (access.size == sizeof(std::uint16_t) &&
      access.address == spi0_base + Spi::buffer_status_offset) {
    return spi0_.stable_buffer_status();
  }
  if (access.size != sizeof(std::uint32_t)) { return {}; }
  switch (access.address) {
    case i2c0_base + I2c::status_offset: return i2c0_.stable_status();
    case i2c1_base + I2c::status_offset: return i2c1_.stable_status();
    default: return {};
  }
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

void McuStartupIo::publish_arm_interval(std::uint64_t core_start, std::uint64_t core_end) noexcept {
  arm_interval_ = {};
  if (core_end <= core_start || scheduler_.state().active || fault_) { return; }
  // The board clock includes EMIFA stalls that the ARM base clock does not count.
  const auto deadline = arm_io_deadline_ ? arm_io_deadline_ : next_event_cycle();
  if (core_start > arm_cycles_ ||
      (deadline && (*deadline < arm_cycles_ || *deadline - arm_cycles_ < core_end - core_start))) {
    return;
  }
  arm_interval_ = {.begin = core_start, .end = core_end, .bus_wait = arm_cycles_ - core_start};
  // Count each unpublished native job once, even across several ARM grants.
  for (auto &work : running_sharc_) {
    if (work) { work->arm_continued = true; }
  }
}

armv5::WaitingPrefix McuStartupIo::poll_gpio(void *owner, armv5::BitPoll request) noexcept {
  auto &board = *static_cast<McuStartupIo *>(owner);
  try {
    return board.poll_ready(request);
  } catch (...) {
    board.fault_ = McuIoFault{.operation = "GPIO input publication",
                              .access = {.address = request.reads.address, .size = 0},
                              .cause = std::current_exception()};
    return {};
  }
}

armv5::WaitingPrefix McuStartupIo::poll_ready(armv5::BitPoll request) {
  constexpr auto input = gpio_base + 0x4a;
  const auto &[reads, bit, expected] = request;
  if (reads.address != input || (bit != 1 && bit != 3) || expected > 1 || !arm_io_deadline_ ||
      fault_ || !word_serial_cursor_ || dsps_ == nullptr || reads.turn_cycles == 0 ||
      reads.turns < 2 || reads.first_cycle < arm_interval_.begin ||
      reads.first_cycle >= arm_interval_.end || !std::in_range<std::uint32_t>(reads.turns)) {
    return {};
  }
  const auto first = reads.first_cycle + arm_interval_.bus_wait;
  const auto end = std::min(*arm_io_deadline_, arm_interval_.end + arm_interval_.bus_wait);
  if (first < arm_cycles_ || first >= end ||
      reads.turns - 1 > (end - first - 1) / reads.turn_cycles) {
    return {};
  }
  static_cast<void>(finish_sharc_owners());
  const auto sample = gpio_.state().banks[dsp_handshake_bank].input;
  if (sample.known != all_gpio_inputs || ((sample.value >> bit) & 1U) == expected) { return {}; }
  if (playback_) { return playback_->prefix(request, first, sample.value); }

  // Only the selected producer can end the wait. Its private DMA can
  // continue to the first unbuffered input. A FLAG change is published
  // at its next issue, never inside the admitted prefix.
  const unsigned producer = bit / 2;
  const auto &next = dsp_issue_[producer];
  const auto last = first + ((reads.turns - 1) * reads.turn_cycles);
  const auto before = sharc_peer_deadline(last + 1);
  if (!next || before <= first + reads.turn_cycles) { return {}; }
  if (*next < before) { static_cast<void>(run_sharc_owners(before - 1, false, producer)); }
  if (fault_ || !next || *next <= first) { return {}; }
  const auto turns = 1 + ((std::min(before, *next) - first - 1) / reads.turn_cycles);
  if (turns < 2) { return {}; }

  // The final halfword also contains the other DSP's status. Bring that
  // owner to the final read before materializing the full ARM result.
  arm_cycles_ = first + ((turns - 1) * reads.turn_cycles);
  dispatch_due_events(arm_cycles_);
  if (fault_) { return {}; }
  const auto result = gpio_.state().banks[dsp_handshake_bank].input;
  if (result.known != all_gpio_inputs || ((result.value >> bit) & 1U) == expected) {
    throw std::logic_error("GPIO changed during a certified ARM waiting prefix");
  }
  completed_ += turns;
  ++handoffs_.gpio_batches;
  handoffs_.gpio_turns += turns;
  return {.turns = static_cast<std::uint32_t>(turns), .last = result.value};
}

template <unsigned int width>
bool McuStartupIo::stable_arm_read(void *owner,
                                   armv5::StableRead request,
                                   std::uint32_t &value) noexcept {
  const auto &board = *static_cast<McuStartupIo *>(owner);
  const auto begin = board.arm_interval_.begin;
  const auto end = board.arm_interval_.end;
  if (board.fault_ || request.first_cycle < begin || request.first_cycle >= end ||
      request.turn_cycles == 0 || request.turns == 0 ||
      request.turns > (end - request.first_cycle) / request.turn_cycles) {
    return false;
  }
  const auto status = board.stable_controller_status({.address = request.address, .size = width});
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
    board.synchronize_arm_access(0);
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

namespace {
bool local_gpio_write(std::uint32_t base,
                      MemoryAccess access,
                      std::uint32_t value,
                      std::optional<std::uint64_t> cursor) {
  if (!cursor) { return false; }
  if (access.size != sizeof(std::uint16_t) || access.address < base) { return false; }
  const auto offset = access.address - base;
  constexpr std::uint32_t bank2_set = 0x40;
  constexpr std::uint32_t bank2_clear = 0x44;
  constexpr std::uint32_t bank3_set = 0x42;
  constexpr std::uint32_t bank3_clear = 0x46;
  constexpr std::uint32_t release_outputs = 0x5;
  // Bank 2 routes the next SPI word. Bank 3 also drives both FLAG0
  // inputs, which must be published before either DSP can continue.
  return offset == bank2_set || offset == bank2_clear ||
         ((offset == bank3_set || offset == bank3_clear) && (value & release_outputs) == 0);
}
}

bool McuStartupIo::access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept try {
  if (event_faulted()) { return false; }
  fault_.reset();
  if (const auto before = arm_io_deadline_) {
    const auto status = writing ? std::nullopt : stable_controller_status(access);
    if (status) {
      static_cast<void>(arm_io_issue_cycle(*before));
      value = *status;
      ++completed_;
      return true;
    }
  }
  auto *const device = std::ranges::find_if(devices_, [access](const Device &mapping) {
    return access.address >= mapping.base && access.address - mapping.base < mapping.size &&
           access.size <= mapping.size - (access.address - mapping.base);
  });
  const bool local_transfer = writing
                                  ? local_gpio_write(gpio_base, access, value, word_serial_cursor_)
                                  : access.address == spi0_base + Spi::buffer_offset;
  if (arm_io_deadline_ && device != devices_.end() &&
      (device->base == panel_base || device->base == aintc_base ||
       device->i2c_controller != nullptr || local_transfer)) {
    static_cast<void>(arm_io_issue_cycle(*arm_io_deadline_));
    return access_local(*device, access, writing, value);
  }
  // Timer compares and UART arrivals already bound this ARM interval.
  // Read the live register at issue and keep the remaining native interval.
  if (!writing && arm_io_deadline_ && device != devices_.end() &&
      (device->base == timer0_base || device->base == timer1_base || device->base == uart1_base)) {
    // A shorter cut supplied by a peer still requires early publication.
    const auto controller = scheduler_.next();
    if (controller && controller->timestamp == *arm_io_deadline_) {
      arm_cycles_ = arm_io_issue_cycle(*arm_io_deadline_);
      return access_device(*device, access, false, value);
    }
  }
  synchronize_arm_access(device == devices_.end() ? 0 : device->base);
  if (event_faulted()) { return false; }
  if (device != devices_.end()) { return access_device(*device, access, writing, value); }
  if (null_leaf_bus_cycle(access, writing, value)) { return true; }
  fault_ = McuIoFault{.operation = writing ? "write" : "read", .access = access, .cause = {}};
  return false;
} catch (...) {

  fault_ = McuIoFault{
      .operation = writing ? "write" : "read", .access = access, .cause = std::current_exception()};
  return false;
}

bool McuStartupIo::access_local(Device device,
                                MemoryAccess access,
                                bool writing,
                                std::uint32_t &value) {
  // SPI completion and controller inputs already bound the ARM interval.
  // Buffered replies, panel selection and AINTC reads retire in program order.
  if (const auto *controller = device.i2c_controller) {
    // The pending completion already bounds this ARM interval. Consuming
    // RX can start another byte, just as a mode write can cancel a transfer.
    const bool active = controller->transfer().has_value();
    device.yield_after_write = false;
    const auto accepted = access_device(device, access, writing, value);
    if (active != controller->transfer().has_value()) { synchronize_arm_access(device.base); }
    return accepted;
  }
  if (device.base == gpio_base) {
    device.yield_after_write = false;
    const auto accepted = access_device(device, access, writing, value);
    if (spi_character_started_) {
      spi_bus_.check_character_selects();
    } else {
      spi_bus_.observe_character_selects();
    }
    return accepted;
  }
  if (!writing || device.base != aintc_base) {
    return access_device(device, access, writing, value);
  }

  // Interrupt selection belongs to the ARM. Acknowledge and reprioritize
  // locally until a change of IRQ or FIQ requires a new sample.
  device.yield_after_write = false;
  const auto lines = aintc_.outputs();
  const auto accepted = access_device(device, access, true, value);
  if (aintc_.outputs() != lines) { synchronize_arm_access(aintc_base); }
  return accepted;
}

void McuStartupIo::publish_mcasp_clock_for_access(std::uint32_t base) {
  if (base != mcasp1_base) { return; }
  if (const auto clock = dsp_devices_.front().application().published_mcasp_clock()) {
    mcasp1_.publish_aclkx_level(*clock);
  }
}

bool McuStartupIo::access_device(const Device &device,
                                 MemoryAccess access,
                                 bool writing,
                                 std::uint32_t &value) {
  synchronize_time_access(device.base, writing);
  publish_mcasp_clock_for_access(device.base);
  auto &registers = *device.registers;
  const bool uart_access = device.base == uart1_base;
  const auto *i2c = device.i2c_controller;
  const auto i2c_pending = i2c != nullptr ? i2c->pending_interrupts() : 0U;
  const bool uart_was_pending = uart_access && uart1_.receive_interrupt();
  const bool uart_was_transmitting = uart_access && uart1_.transmit_active();
  const MemoryAccess offset{.address = access.address - device.base, .size = access.size};
  const bool pwm = device.base == ehrpwm0_base;
  if (pwm || (device.base == syscfg_base && offset.address == Syscfg::cfgchip1_offset)) {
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
      if (mcu_ != nullptr && device.yield_after_write) { mcu_->request_yield(); }
    } else {
      value = static_cast<std::uint32_t>(registers.read(offset));
    }
  } catch (...) {
    registers.abort_instruction();
    throw;
  }
  registers.commit_instruction();
  // Local GPIO writes publish only the ARM route in access_local.
  if (device.base != gpio_base || device.yield_after_write) {
    publish_device_access(device.base, writing);
  }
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
