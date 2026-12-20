// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/board_trace.hpp"
#include "vi/board/dac_serial.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/board/sharc_serial_timing.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_dai_data.hpp"
#include "vi/dsp/peripherals/sharc_dai_pin.hpp"
#include "vi/dsp/peripherals/sharc_dai_timing.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <ios>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>

namespace lead_a1 {
namespace {

// DAI PB01/02 and PB09/10 are the two data pairs. PB03/04 carry PCG B.
constexpr std::array linked_pads{0U, 1U, 2U, 3U, 8U, 9U};
constexpr auto linked_timing_pad_mask = (1U << 2) | (1U << 3);
constexpr std::uint32_t linked_pad_mask = [] {
  std::uint32_t mask{};
  for (const auto pin : linked_pads) { mask |= 1U << pin; }
  return mask;
}();
constexpr unsigned int transport1_pb06 = 5;
constexpr unsigned int transport1_pb05 = 4;
constexpr unsigned int pcg_timing_source = 28;
constexpr unsigned int pcg_pin_clock_source = 0x38;
constexpr unsigned int pcg_pin_frame_source = 0x3a;
constexpr unsigned int sport_data_source = 0x14;
constexpr unsigned int sport_enable_source = 0x0a;

std::optional<bool> pin_level(SharcDaiPinDrive first, SharcDaiPinDrive second, unsigned int pin) {
  const auto mask = 1U << pin;
  const bool high = ((first.high | second.high) & mask) != 0;
  const bool low = ((first.low | second.low) & mask) != 0;
  if (((first.unresolved | second.unresolved) & mask) != 0 || high == low) { return {}; }
  return high;
}

}

bool SharcApplicationIo::tdm_timing_pads(const SharcApplicationIo &peer) const {
  constexpr unsigned int clock_pin = 2;
  constexpr unsigned int frame_pin = 3;
  constexpr unsigned int low = 0;
  constexpr unsigned int high = 1;
  return dai_pin_.routes_from({.pin = clock_pin, .source = pcg_pin_clock_source + 1}) &&
         dai_pin_.routes_from({.pin = frame_pin, .source = pcg_pin_frame_source + 1}) &&
         dai_enable_.routes_from({.pin = clock_pin, .source = high}) &&
         dai_enable_.routes_from({.pin = frame_pin, .source = high}) &&
         peer.dai_enable_.routes_from({.pin = clock_pin, .source = low}) &&
         peer.dai_enable_.routes_from({.pin = frame_pin, .source = low});
}

SharcApplicationIo::PairedTdmWords
SharcApplicationIo::begin_paired_tdm_transmit(SharcApplicationIo &peer, bool starts_frame) {
  return {.first_to_peer = sports_[0].begin_tdm_slot(starts_frame),
          .peer_to_first = peer.sports_[0].begin_tdm_slot(starts_frame)};
}

void SharcApplicationIo::begin_paired_tdm_receive(SharcApplicationIo &peer, bool starts_frame) {
  constexpr unsigned int receiver = 1;
  static_cast<void>(sports_[receiver].begin_tdm_slot(starts_frame));
  static_cast<void>(peer.sports_[receiver].begin_tdm_slot(starts_frame));
}

void SharcApplicationIo::finish_paired_tdm_transmit(SharcApplicationIo &peer) {
  sports_[0].complete_tdm_slot();
  peer.sports_[0].complete_tdm_slot();
}

void SharcApplicationIo::finish_paired_tdm_receive(SharcApplicationIo &peer,
                                                   const PairedTdmWords &words) {
  constexpr unsigned int receiver = 1;
  sports_[receiver].complete_tdm_slot(words.peer_to_first);
  peer.sports_[receiver].complete_tdm_slot(words.first_to_peer);
}

bool SharcApplicationIo::serial_clock_running() const {
  return source_clock_ && power_.enabled(SharcClockGate::dai) && pcg_.signals(1).clock.has_value();
}

std::optional<bool> SharcApplicationIo::published_mcasp_clock() const noexcept {
  constexpr unsigned int pcg_b = 1;
  return word_pcg_[pcg_b].clock;
}

void SharcApplicationIo::start_serial_dma(SharcControl &control,
                                          SharcSpi &spi,
                                          const SharcMemoryBusState &bus,
                                          SharcMemoryBus::CompletionTrace trace) {
  if (serial_dma_ || spi.dma_word_request()) {
    throw std::logic_error("SHARC serial DMA requires an idle boot DMA handoff");
  }
  std::array<SharcSport *, sport_count> ports{};
  for (unsigned int port = 0; port < ports.size(); ++port) { ports[port] = &sports_[port]; }
  // The firmware sets rotation. Start the VM's first scan at SPORT01.
  const SharcDmaFabricState initial{.memory_bus = bus,
                                    .arbiter = {.heads = 1, .mode = control.dma_rotation()}};
  serial_dma_.emplace(control, memory_, spi, pdap_, ports, initial, &dai_interrupt_);
  serial_dma_->memory_bus().trace_completions(trace);
}

void SharcApplicationIo::route_pcg_outputs() {
  for (auto unit = static_cast<unsigned int>(dac_next_boundary_.has_value());
       unit < routed_pcg_.size();
       ++unit) {
    const auto signals = pcg_.signals(unit);
    if (routed_pcg_[unit] == signals) { continue; }
    const auto [clock, frame] = signals;
    dai_clock_.source(pcg_timing_source + unit, clock);
    dai_frame_.source(pcg_timing_source + unit, frame);
    dai_pin_.source(pcg_pin_clock_source + unit, clock);
    dai_pin_.source(pcg_pin_frame_source + unit, frame);
    routed_pcg_[unit] = signals;
  }
}

void SharcApplicationIo::route_sport_outputs() {
  for (const auto &sport : sports_) {
    const auto port = sport.number();
    if ((port == dac_sport && dac_next_boundary_) || uses_sport_word_link(port)) { continue; }
    const auto signals = sport.clock_enabled() ? sport.signals() : SharcSportSignals{};
    if (routed_sport_[port] == signals) { continue; }
    for (unsigned int lane = 0; lane < signals.data.size(); ++lane) {
      const auto data = sport_data_source + (2 * port) + lane;
      dai_pin_.source(data, signals.data[lane]);
      dai_data_.source(data, signals.data[lane]);
      dai_enable_.source(sport_enable_source + (4 * port) + lane, signals.enable[lane]);
    }
    routed_sport_[port] = signals;
  }
}

void SharcApplicationIo::sample_pad(unsigned int pin, std::optional<bool> level) {
  if (pad_levels_.at(pin) == level) { return; }
  dai_clock_.source(pin, level);
  dai_frame_.source(pin, level);
  dai_pin_.source(pin, level);
  dai_data_.source(pin, level);
  pad_levels_[pin] = level;
}

void SharcApplicationIo::receive_cs3_byte(std::uint8_t byte) {
  if (memory_.active()) { throw std::logic_error("CS3 byte during a SHARC transaction"); }
  // CS3 shares the DAI buffer enables. The word transport advances SPORT
  // control latches without routing the intermediate serial pin samples.
  route_sport_outputs();
  constexpr unsigned int pb11_clock = 10;
  constexpr unsigned int pb12_hold = 11;
  constexpr unsigned int pb13_data = 12;
  constexpr std::uint32_t data_mask = 0xffU << pb13_data;
  constexpr auto input_mask = data_mask | (1U << pb11_clock) | (1U << pb12_hold);
  const auto drive = dai_pin_.drives(dai_enable_, input_mask);
  if (drive.unresolved != 0) {
    throw std::runtime_error("CS3 encountered an unresolved SHARC PDAP pad");
  }
  if (drive.high_impedance != input_mask) {
    throw std::runtime_error("CS3 and SHARC both drive a PDAP pad");
  }
  constexpr SharcDaiTimingTap pdap_input{.word = 2, .field = 3};
  if (!dai_clock_.routes_from(pdap_input, pb11_clock) ||
      !dai_frame_.routes_from(pdap_input, pb12_hold)) {
    throw std::runtime_error("The live PDAP routes do not select CS3 byte acquisition");
  }
  pdap_.receive_dai_byte(byte);
}

void SharcApplicationIo::sample_serial_pads(SharcApplicationIo &peer,
                                            std::optional<bool> external_data,
                                            BoardTrace trace,
                                            std::uint64_t timestamp,
                                            std::uint8_t phase) {
  const auto sample = [&](SharcApplicationIo &io,
                          std::uint8_t transport,
                          unsigned int pin,
                          std::optional<bool> level) {
    const bool changed = trace.observe != nullptr && io.pad_levels_[pin] != level;
    io.sample_pad(pin, level);
    if (changed) {
      constexpr std::uint64_t unknown = 2;
      trace.emit({.tick = timestamp,
                  .value = level ? std::uint64_t{*level} : unknown,
                  .address = pin,
                  .kind = BoardTraceKind::sport_pad,
                  .transport = transport,
                  .phase = phase});
    }
  };
  const auto linked_mask = tdm_words_enabled_ ? linked_timing_pad_mask : linked_pad_mask;
  const auto first = dai_pin_.drives(dai_enable_, linked_mask);
  const auto second = peer.dai_pin_.drives(peer.dai_enable_, linked_mask | (1U << transport1_pb06));
  for (const auto pin : linked_pads) {
    if ((linked_mask & (1U << pin)) == 0) { continue; }
    const auto value = pin_level(first, second, pin);
    sample(*this, 0, pin, value);
    sample(peer, 1, pin, value);
  }
  // The VM gives the undriven DSP1 input a low level while McASP is in reset.
  const bool listening = (second.high_impedance & (1U << transport1_pb06)) != 0;
  if (!listening && external_data) { throw std::runtime_error("Conflicting drivers on DSP1 PB06"); }
  const auto pb06 = listening ? std::optional{external_data.value_or(false)}
                              : pin_level(second, {}, transport1_pb06);
  sample(peer, 1, transport1_pb06, pb06);
}

void SharcApplicationIo::sample_sport_clocks() {
  for (auto &sport : sports_) {
    const auto port = sport.number();
    if (!sport.clock_enabled() || (port == dac_sport && dac_next_boundary_)) { continue; }
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    auto &lines = sport_lines_[port];
    lines.clock = dai_clock_.output(tap);
    lines.frame = dai_frame_.output(tap);
    if (!uses_sport_word_link(port) && sport.serial_clock_level() == false && lines.clock == true) {
      sport.advance_sclk(1);
    }
  }
}

void SharcApplicationIo::observe_sports(bool transmitting,
                                        const SerialPeer *dac,
                                        std::uint64_t timestamp) {
  std::array<std::optional<bool>, 2 * std::size_t{sport_count}> data{};
  dai_data_.outputs(data);
  for (auto &sport : sports_) {
    const auto port = sport.number();
    if (!sport.clock_enabled() || sport.transmits() != transmitting ||
        (port == dac_sport && dac_next_boundary_) || uses_sport_word_link(port)) {
      continue;
    }
    auto &lines = sport_lines_[port];
    const auto lane_a = 2 * std::size_t{port};
    lines.data = {data[lane_a], data[lane_a + 1]};
    try {
      if (dac != nullptr && port == dac_sport) {
        if (const auto word =
                sport.observe_stereo32(lines, dac_word_phase_ == DacWordPhase::acquire)) {
          dac_word_phase_ = DacWordPhase::streaming;
          dac->observe_dac_word(dac->owner, *word, timestamp);
          if (word->stage == SharcStereoWordEvent::Stage::start && dac->observe_dac == nullptr) {
            schedule_dac_after_start();
          }
        }
      } else {
        sport.observe(lines);
      }
    } catch (const std::exception &error) {
      throw std::runtime_error("SHARC SPORT" + std::to_string(port) + ": " + error.what());
    }
  }
}

bool SharcApplicationIo::exclusive_dac_word_route() const {
  constexpr auto dac_data_a = sport_data_source + (2 * dac_sport);
  constexpr auto dac_data_b = dac_data_a + 1;
  constexpr std::array dac_sources{
      pcg_pin_clock_source, pcg_pin_frame_source, dac_data_a, dac_data_b};
  const auto undriven = dai_pin_.drives(dai_enable_, linked_pad_mask).high_impedance;
  for (const auto pin : linked_pads) {
    if ((undriven & (1U << pin)) != 0) { continue; }
    for (const auto source : dac_sources) {
      if (dai_pin_.may_route_from({.pin = pin, .source = source})) { return false; }
    }
  }
  constexpr auto sports_data_mask = ((1U << (2 * sport_count)) - 1) & ~(3U << (2 * dac_sport));
  for (unsigned int port = 0; port < sports_.size(); ++port) {
    if (port == dac_sport) { continue; }
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    if (dai_clock_.may_route_from(tap, pcg_timing_source) ||
        dai_frame_.may_route_from(tap, pcg_timing_source)) {
      return false;
    }
  }
  return ((dai_data_.routed_destinations(dac_data_a) | dai_data_.routed_destinations(dac_data_b)) &
          sports_data_mask) == 0;
}

void SharcApplicationIo::schedule_dac_after_start() {
  const auto phase = pcg_.stereo_a_phase();
  using Phase = SharcStereoClockPhase;
  if (phase && phase->position % Phase::source_cycles_per_word == phase->first_sample_offset &&
      sports_[dac_sport].stereo32_settled() && exclusive_dac_word_route()) {
    dac_next_boundary_ = phase->position + Phase::last_sample;
  }
}

void SharcApplicationIo::advance_dac_boundary(SerialPeer external, std::uint64_t timestamp) {
  if (!dac_next_boundary_) { return; }
  const auto phase = pcg_.stereo_a_phase();
  if (!phase) { throw std::runtime_error("Unqualified PCG A phase on transport 0 SPORT2"); }
  if (phase->position != *dac_next_boundary_) { return; }
  using Phase = SharcStereoClockPhase;
  const auto offset = phase->position % Phase::source_cycles_per_word;
  const bool start = offset == 0;
  const bool first_sample = offset == phase->first_sample_offset;
  const bool complete = offset == phase->first_sample_offset + Phase::last_sample;
  const bool high = phase->position < Phase::source_cycles_per_word;
  SharcStereoWordEvent event{.stage = SharcStereoWordEvent::Stage::start, .high = high};
  if (start || complete) { event = sports_[dac_sport].advance_stereo32(high, start); }
  *dac_next_boundary_ =
      complete ? (phase->position - offset + Phase::source_cycles_per_word) % Phase::period
               : phase->position + (first_sample ? Phase::last_sample : phase->first_sample_offset);
  ++scheduled_dac_boundaries_;
  if (external.observe_dac_word != nullptr && (first_sample || complete)) {
    external.observe_dac_word(external.owner, event, timestamp);
  }
}

std::uint32_t SharcApplicationIo::quiet_dac_samples() const {
  if (!dac_next_boundary_) { return std::numeric_limits<std::uint32_t>::max(); }
  const auto phase = pcg_.stereo_a_phase();
  if (!phase || !source_clock_) { return 0; }
  const auto rises = (*dac_next_boundary_ + SharcStereoClockPhase::period - phase->position) %
                     SharcStereoClockPhase::period;
  return source_clock_.value().samples_before_clkin_rise(static_cast<std::uint16_t>(rises));
}

void SharcApplicationIo::update_dac_word_route(SerialPeer external) {
  if (dac_next_boundary_ && external.observe_dac != nullptr) {
    throw std::logic_error("DAC pin observer attached to an active word producer");
  }
  const bool dac_words = external.observe_dac_word != nullptr || dac_next_boundary_.has_value();
  if (!dac_words) {
    dac_word_phase_ = DacWordPhase::detached;
    dac_word_route_dirty_ = true;
    return;
  }
  if (!power_.enabled(SharcClockGate::dai) || !sports_[dac_sport].clock_enabled() ||
      !sports_[dac_sport].transmits()) {
    throw std::runtime_error("Inactive DAC word source on transport 0 SPORT2");
  }
  if (!dac_word_route_dirty_) { return; }
  require_dac_word_route();
  if (dac_next_boundary_) {
    if (!exclusive_dac_word_route()) {
      throw std::runtime_error("DAC word source also feeds another live transport");
    }
    if (!sports_[dac_sport].stereo32_settled()) {
      throw std::runtime_error("Unsettled DAC word source on transport 0 SPORT2");
    }
  }
  const auto unsettled = [](const auto &device) {
    return std::ranges::any_of(device.pending,
                               [](const auto &effect) { return effect.has_value(); });
  };
  // Posted writes and their timed routing effects both precede the next admission.
  dac_word_route_dirty_ = !iop_.can_advance_idle(0) || unsettled(dai_clock_.state()) ||
                          unsettled(dai_frame_.state()) || unsettled(dai_data_.state()) ||
                          unsettled(dai_pin_.state()) || unsettled(dai_enable_.state());
}

void SharcApplicationIo::require_dac_word_route() const {
  if (!dac_word_routes()) {
    throw std::runtime_error("Unsupported DAC word route from transport 0 SPORT2 and PCG A");
  }
}

SharcSportLines SharcApplicationIo::external_serial_lines() const {
  // Use transport 1 SPORT0 timing and the direction indicated by the guest SRU.
  const auto drives = dai_pin_.drives(dai_enable_, 1U << transport1_pb05);
  auto lines = sport_lines_.front();
  lines.data = {pin_level(drives, {}, transport1_pb05), std::nullopt};
  return lines;
}

DacSerialPins SharcApplicationIo::dac_pins() const {
  // The candidate DAC input follows the first DSP's driven DAI pads.
  constexpr unsigned int pb05 = 4;
  constexpr unsigned int pb06 = 5;
  constexpr unsigned int pb07 = 6;
  constexpr unsigned int pb08 = 7;
  constexpr auto dac_pads = (1U << pb05) | (1U << pb06) | (1U << pb07) | (1U << pb08);
  const auto pins = dai_pin_.drives(dai_enable_, dac_pads);
  return {.clock = pin_level(pins, {}, pb07),
          .frame = pin_level(pins, {}, pb08),
          .data = {pin_level(pins, {}, pb05), pin_level(pins, {}, pb06)}};
}

bool SharcApplicationIo::can_repeat_serial() const {
  for (auto unit = static_cast<unsigned int>(dac_next_boundary_.has_value());
       unit < routed_pcg_.size();
       ++unit) {
    if (routed_pcg_[unit] != pcg_.signals(unit)) { return false; }
  }
  std::array<std::optional<bool>, 2 * std::size_t{sport_count}> data{};
  dai_data_.outputs(data);
  for (const auto &sport : sports_) {
    const auto port = sport.number();
    if ((port == dac_sport && dac_next_boundary_) || uses_sport_word_link(port)) { continue; }
    const auto enabled = sport.clock_enabled();
    const auto signals = enabled ? sport.signals() : SharcSportSignals{};
    if (routed_sport_[port] != signals) { return false; }
    if (!enabled) { continue; }
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    const auto lane = 2 * std::size_t{port};
    const SharcSportLines lines{.clock = dai_clock_.output(tap),
                                .frame = dai_frame_.output(tap),
                                .data = {data[lane], data[lane + 1]}};
    if (lines != sport_lines_[port] || !sport.can_repeat_sample(lines)) { return false; }
  }
  return true;
}

bool SharcApplicationIo::pads_unchanged(const SharcApplicationIo &peer,
                                        std::optional<bool> external_data) const {
  const auto linked_mask = tdm_words_enabled_ ? linked_timing_pad_mask : linked_pad_mask;
  const auto first = dai_pin_.drives(dai_enable_, linked_mask);
  constexpr auto input_pin = 1U << transport1_pb06;
  const auto second = peer.dai_pin_.drives(peer.dai_enable_, linked_mask | input_pin);
  for (const auto pin : linked_pads) {
    if ((linked_mask & (1U << pin)) == 0) { continue; }
    const auto level = pin_level(first, second, pin);
    if (pad_levels_[pin] != level || peer.pad_levels_[pin] != level) { return false; }
  }
  const bool listening = (second.high_impedance & input_pin) != 0;
  if (!listening && external_data) { return false; }
  // The first pin exchange supplies a low PB06. A subsequent high level
  // could affect routed timing even though the final pin sample is unchanged.
  const auto level = listening ? std::optional{false} : pin_level(second, {}, transport1_pb06);
  return external_data != true && peer.pad_levels_[transport1_pb06] == level;
}

std::uint32_t SharcApplicationIo::quiet_serial_clocks(const SharcApplicationIo &peer,
                                                      SerialPeer external,
                                                      std::uint32_t limit) const {
  if (external.word_transport) { return quiet_word_serial_clocks(peer, external, limit); }
  if (limit < 2 || external.held_input == nullptr || !source_clock_ || !peer.source_clock_ ||
      !serial_dma_ || !peer.serial_dma_ || memory_.active() || peer.memory_.active() ||
      !power_.enabled(SharcClockGate::dai) || !peer.power_.enabled(SharcClockGate::dai) ||
      ((external.observe_dac_word != nullptr || dac_next_boundary_) &&
       (dac_word_route_dirty_ || !sports_[dac_sport].clock_enabled() ||
        !sports_[dac_sport].transmits())) ||
      (dac_next_boundary_ &&
       (external.observe_dac != nullptr || !sports_[dac_sport].stereo32_settled()))) {
    return 0;
  }
  const auto before_serial =
      std::min({limit,
                quiet_dac_samples(),
                quiet_tdm_samples(peer),
                source_clock_->repeatable_samples(pcg_, dac_next_boundary_.has_value()),
                peer.source_clock_->repeatable_samples(peer.pcg_)});
  const auto first = serial_dma_->quiet_prefix(before_serial);
  auto clocks = static_cast<std::uint32_t>(peer.serial_dma_->quiet_prefix(first));
  clocks = quiet_application_clocks(clocks);
  clocks = peer.quiet_application_clocks(clocks);
  if (clocks < 2 || !can_repeat_serial() || !peer.can_repeat_serial()) { return 0; }
  const auto pins = external.observe_dac != nullptr ? dac_pins() : DacSerialPins{};
  const auto held = external.held_input(external.owner, peer.external_serial_lines(), pins);
  return held && pads_unchanged(peer, held->data) ? clocks : 0;
}

std::uint32_t SharcApplicationIo::advance_quiet_serial_with(SharcApplicationIo &peer,
                                                            SerialPeer external,
                                                            std::uint32_t limit) {
  const auto clocks = quiet_serial_clocks(peer, external, limit);
  if (clocks == 0) { return 0; }
  if (external.word_transport) {
    age_quiet_word_serial(peer, clocks);
  } else {
    age_quiet_serial(peer, clocks);
  }
  return clocks;
}

bool SharcApplicationIo::advance_exact_quiet_serial_with(SharcApplicationIo &peer,
                                                         SerialPeer external,
                                                         std::uint32_t clocks) {
  if (clocks == 0 || quiet_serial_clocks(peer, external, clocks) != clocks) { return false; }
  if (external.word_transport) {
    age_quiet_word_serial(peer, clocks);
  } else {
    age_quiet_serial(peer, clocks);
  }
  return true;
}

void SharcApplicationIo::age_quiet_serial(SharcApplicationIo &peer, std::uint32_t clocks) {
  if (!serial_dma_ || !peer.serial_dma_ || !source_clock_ || !peer.source_clock_) {
    throw std::logic_error("SHARC quiet serial owners disappeared");
  }
  if (!serial_dma_->advance_idle(clocks) || !peer.serial_dma_->advance_idle(clocks) ||
      !source_clock_->advance_after_samples(pcg_, clocks, dac_next_boundary_.has_value()) ||
      !peer.source_clock_->advance_after_samples(peer.pcg_, clocks)) {
    throw std::logic_error("SHARC quiet serial interval changed after admission");
  }
  advance_tdm_clock(clocks);
}

std::optional<SharcApplicationIo::PairedTdmFrame>
SharcApplicationIo::project_paired_tdm_frame() const {
  constexpr unsigned int pcg_b = 1;
  if (!source_clock_ || !pcg_.signals(pcg_b).clock.has_value()) { return {}; }
  const auto clock = pcg_.settled_edges(pcg_b, false);
  const auto frame = pcg_.settled_edges(pcg_b, true);
  if (!clock || !frame) { return {}; }
  const auto next = source_clock_->sample_of(*frame, true, 0);
  if (!next || *next > std::numeric_limits<std::uint32_t>::max()) { return {}; }

  const auto frame_window = static_cast<std::uint32_t>(*next);
  PairedTdmFrame plan;
  for (std::uint32_t slot = 0; slot < PairedTdmFrame::slots; ++slot) {
    const auto word = sharc_serial_word_boundary(
        *source_clock_, *clock, frame_window, false, PairedTdmFrame::slots, slot);
    if (!word) { return {}; }
    plan.boundaries[slot] = *word;
  }
  return plan;
}

void SharcApplicationIo::begin_tdm_frame(SharcApplicationIo &peer, SharcPcgSignals live) {
  constexpr unsigned int pcg_b = 1;
  if (word_pcg_[pcg_b].frame != false || live.frame != true) { return; }
  if (paired_tdm_frame_) { throw std::runtime_error("A PCG B frame crossed an open SPORT word"); }
  validate_tdm_link_routes(peer);
  tdm_words_enabled_ = true;
  peer.tdm_words_enabled_ = true;
  paired_tdm_frame_ = project_paired_tdm_frame();
  if (!paired_tdm_frame_) {
    throw std::runtime_error("The live PCG B phase cannot project twelve complete TDM words");
  }
}

bool SharcApplicationIo::mcasp_word_routes(const SharcApplicationIo &peer) {
  constexpr unsigned int transmitter = 2;
  constexpr unsigned int receiver = 3;
  constexpr unsigned int sport2a = sport_data_source + (2 * transmitter);
  constexpr unsigned int enable_sport2a = sport_enable_source + (4 * transmitter);
  constexpr unsigned int sport3a_data = 2 * receiver;
  constexpr unsigned int clock = 2;
  constexpr unsigned int frame = 3;
  constexpr unsigned int low = 0;
  constexpr unsigned int high = 1;
  const auto &enable = peer.dai_enable_;
  const bool transmits = enable.routes_from({.pin = transport1_pb05, .source = high}) ||
                         enable.routes_from({.pin = transport1_pb05, .source = enable_sport2a});
  if (!peer.dai_pin_.routes_from({.pin = transport1_pb05, .source = sport2a}) || !transmits ||
      !enable.routes_from({.pin = transport1_pb06, .source = low}) ||
      !peer.dai_data_.routes_from(sport3a_data, transport1_pb06)) {
    return false;
  }
  constexpr std::array ports{transmitter, receiver};
  return std::ranges::all_of(ports, [&](unsigned int port) {
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    const auto mode = peer.sports_[port].tdm32_mode();
    return mode && mode->slots == PairedTdmFrame::slots && mode->channels == 1U &&
           mode->transmitting == (port == transmitter) && !mode->rising_sample &&
           peer.dai_clock_.routes_from(tap, clock) && peer.dai_frame_.routes_from(tap, frame);
  });
}

void SharcApplicationIo::drive_tdm_words(SharcApplicationIo &peer) {
  if (!paired_tdm_frame_) { return; }
  auto &plan = *paired_tdm_frame_;
  validate_tdm_link_routes(peer);
  const auto word = plan.boundaries.at(plan.slot);
  constexpr unsigned int host_tx = 2;
  if (!mcasp_word_routes(peer)) {
    throw std::runtime_error("The DSP1 SPORT route to McASP changed in a direct TDM frame");
  }
  if (plan.clock == word.transmit_start) {
    plan.words = begin_paired_tdm_transmit(peer, plan.slot == 0);
    plan.dsp_to_mcasp = peer.sports_[host_tx].begin_tdm_slot(plan.slot == 0).front();
  }
  if (plan.clock == word.complete) {
    finish_paired_tdm_transmit(peer);
    peer.sports_[host_tx].complete_tdm_slot();
  }
}

void SharcApplicationIo::exchange_mcasp_word(SerialPeer external, SharcPcgSignals previous_timing) {
  constexpr unsigned int pcg_b = 1;
  const auto timing = word_pcg_[pcg_b];
  if (external.mcasp_clock == nullptr || external.mcasp_word_start == nullptr ||
      external.mcasp_word_finish == nullptr || external.mcasp_quiet == nullptr) {
    throw std::runtime_error("Missing McASP word or clock owner");
  }
  if (timing.clock && !external.mcasp_quiet(external.owner)) {
    external.mcasp_clock(external.owner,
                         *timing.clock,
                         previous_timing.clock == false && *timing.clock,
                         timing.frame.has_value());
  }
  if (!paired_tdm_frame_) { return; }
  if (!timing.clock || !timing.frame) {
    throw std::runtime_error("Missing McASP timing in an open direct TDM frame");
  }
  auto &plan = *paired_tdm_frame_;
  const auto word = plan.boundaries.at(plan.slot);
  if (plan.clock == word.transmit_start) {
    plan.mcasp_to_dsp =
        external.mcasp_word_start(external.owner, plan.slot == 0, *timing.frame).value_or(0);
  }
  if (plan.clock == word.complete) {
    external.mcasp_word_finish(external.owner, *timing.frame, plan.dsp_to_mcasp);
  }
}

void SharcApplicationIo::sample_tdm_words(SharcApplicationIo &peer) {
  if (!paired_tdm_frame_) { return; }
  auto &plan = *paired_tdm_frame_;
  const auto word = plan.boundaries.at(plan.slot);
  constexpr unsigned int host_rx = 3;
  if (plan.clock == word.receive_start) {
    begin_paired_tdm_receive(peer, plan.slot == 0);
    static_cast<void>(peer.sports_[host_rx].begin_tdm_slot(plan.slot == 0));
  }
  if (plan.clock == word.complete) {
    if (!plan.words) { throw std::logic_error("SPORT word completion lost its transmitter"); }
    finish_paired_tdm_receive(peer, *plan.words);
    peer.sports_[host_rx].complete_tdm_slot({plan.mcasp_to_dsp, {}});
    plan.words.reset();
    ++scheduled_sport_slots_;
    if (++plan.slot == PairedTdmFrame::slots) {
      paired_tdm_frame_.reset();
      return;
    }
  }
  ++plan.clock;
}

std::uint32_t SharcApplicationIo::quiet_frame_prefix(unsigned int unit,
                                                     bool rising_only,
                                                     std::uint32_t limit) const {
  if (!source_clock_) { return 0; }
  const auto current = pcg_.signals(unit).frame;
  const auto previous = word_pcg_.at(unit).frame;
  if (!previous || !current || (*previous != *current && (!rising_only || *current))) { return 0; }
  const auto frame = pcg_.settled_edges(unit, true);
  const auto next =
      frame ? source_clock_->sample_of(*frame, rising_only || !*current, 0) : std::nullopt;
  return next ? static_cast<std::uint32_t>(std::min<std::uint64_t>(limit, *next)) : 0;
}

std::uint32_t SharcApplicationIo::quiet_dac_word_prefix(std::uint32_t limit) const {
  constexpr unsigned int pcg_a = 0;
  if (!dac_half_plan_) { return quiet_frame_prefix(pcg_a, false, limit); }
  const auto &dac = *dac_half_plan_;
  const std::array deadlines{dac.boundary.receive_start, dac.boundary.complete};
  const auto *const next =
      std::ranges::find_if(deadlines, [&](auto deadline) { return deadline >= dac.clock; });
  if (next == deadlines.end()) { throw std::logic_error("Lost direct DAC quiet deadline"); }
  return std::min(limit, *next - dac.clock);
}

std::uint32_t SharcApplicationIo::quiet_tdm_word_prefix(std::uint32_t limit) const {
  constexpr unsigned int pcg_b = 1;
  if (!paired_tdm_frame_) { return quiet_frame_prefix(pcg_b, true, limit); }
  const auto &plan = *paired_tdm_frame_;
  const auto word = plan.boundaries.at(plan.slot);
  const std::array deadlines{word.transmit_start, word.receive_start, word.complete};
  const auto *const next =
      std::ranges::find_if(deadlines, [&](auto deadline) { return deadline >= plan.clock; });
  if (next == deadlines.end()) { throw std::logic_error("Lost direct TDM quiet deadline"); }
  return std::min(limit, *next - plan.clock);
}

std::uint32_t SharcApplicationIo::quiet_word_serial_clocks(const SharcApplicationIo &peer,
                                                           SerialPeer external,
                                                           std::uint32_t limit) const {
  constexpr unsigned int unused_first_sport = 3;
  if (!serial_dma_ || !peer.serial_dma_ || !source_clock_ || !peer.source_clock_ ||
      tdm_word_route_dirty_ || peer.tdm_word_route_dirty_ || external.mcasp_quiet == nullptr ||
      external.mcasp_clock == nullptr || !external.mcasp_quiet(external.owner) ||
      !tdm_words_enabled_ || !mcasp_word_routes(peer) || !dac_word_routes() ||
      !sports_[dac_sport].stereo32_settled() || !sports_[unused_first_sport].serial_disabled()) {
    return 0;
  }
  const auto before_serial = quiet_tdm_word_prefix(quiet_dac_word_prefix(limit));
  const auto first = serial_dma_->quiet_prefix(before_serial);
  // The trace observes effects at the word, DMA and control deadlines.
  auto clocks = static_cast<std::uint32_t>(peer.serial_dma_->quiet_prefix(first));
  clocks = quiet_application_clocks(clocks);
  clocks = peer.quiet_application_clocks(clocks);
  if (clocks < 2) { return 0; }
  const auto before_control = quiet_word_control_prefix(peer, clocks);
  return before_control >= 2 ? before_control : 0;
}

void SharcApplicationIo::age_quiet_word_serial(SharcApplicationIo &peer, std::uint32_t clocks) {
  if (!serial_dma_ || !peer.serial_dma_ || !source_clock_ || !peer.source_clock_) {
    throw std::logic_error("Lost direct TDM quiet owners");
  }
  if (!serial_dma_->advance_idle(clocks) || !peer.serial_dma_->advance_idle(clocks) ||
      !peer.source_clock_->advance_internal(peer.pcg_, clocks)) {
    throw std::logic_error("The admitted TDM quiet interval changed before publication");
  }
  if (!source_clock_->advance_internal(pcg_, clocks - 1)) {
    throw std::logic_error("Lost the direct DAC or McASP quiet owner");
  }
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  word_pcg_ = {pcg_.signals(pcg_a), pcg_.signals(pcg_b)};
  if (!word_pcg_[pcg_b].clock || !source_clock_->advance_internal(pcg_, 1)) {
    throw std::logic_error("Lost the last quiet McASP clock sample");
  }
  if (dac_half_plan_) { dac_half_plan_->clock += clocks; }
  if (paired_tdm_frame_) { paired_tdm_frame_->clock += clocks; }
}

bool SharcApplicationIo::dac_word_routes() const {
  constexpr unsigned int data_a = 4;
  constexpr unsigned int data_b = 5;
  constexpr unsigned int clock = 6;
  constexpr unsigned int frame = 7;
  constexpr unsigned int sport2a = sport_data_source + (2 * dac_sport);
  constexpr unsigned int enable_sport2a = sport_enable_source + (4 * dac_sport);
  constexpr unsigned int high = 1;
  const auto driven = [&](unsigned int pin, unsigned int source, unsigned int enable) {
    return dai_pin_.routes_from({.pin = pin, .source = source}) &&
           dai_enable_.routes_from({.pin = pin, .source = enable});
  };
  const auto data = [&](unsigned int pin, unsigned int lane) {
    return driven(pin, sport2a + lane, enable_sport2a + lane) || driven(pin, sport2a + lane, high);
  };
  constexpr SharcDaiTimingTap timing{.word = 0, .field = dac_sport};
  return driven(clock, pcg_pin_clock_source, high) && driven(frame, pcg_pin_frame_source, high) &&
         data(data_a, 0) && data(data_b, 1) && dai_clock_.routes_from(timing, pcg_timing_source) &&
         dai_frame_.routes_from(timing, pcg_timing_source);
}

std::optional<bool> SharcApplicationIo::dac_partial_phase() const noexcept {
  if (!dac_half_plan_ || dac_half_plan_->clock <= dac_half_plan_->boundary.receive_start ||
      dac_half_plan_->clock >= dac_half_plan_->boundary.complete) {
    return {};
  }
  return dac_half_plan_->high;
}

void SharcApplicationIo::begin_dac_half(SharcPcgSignals live) {
  constexpr unsigned int pcg_a = 0;
  const auto before = word_pcg_[pcg_a];
  if (!before.frame || !live.frame || before.frame == live.frame) { return; }
  if (dac_half_plan_ || !source_clock_ || !dac_word_routes() ||
      !sports_[dac_sport].stereo32_settled()) {
    throw std::runtime_error("PCG A half frame reached an unqualified DAC transport");
  }
  const auto bit_clock = pcg_.settled_edges(pcg_a, false);
  const auto frame = pcg_.settled_edges(pcg_a, true);
  if (!bit_clock || !frame) { throw std::runtime_error("PCG A DAC phase is not projectable"); }
  const auto next = source_clock_->sample_of(*frame, !*live.frame, 0);
  if (!next || *next > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error("Missing end of the projected PCG A half frame");
  }
  const bool at_anchor = before.clock == false && live.clock == true;
  const auto boundary = sharc_serial_word_boundary(
      *source_clock_, *bit_clock, static_cast<std::uint32_t>(*next), true, 1, 0, at_anchor);
  if (!boundary) { throw std::runtime_error("PCG A phase did not yield a full DAC word"); }
  static_cast<void>(sports_[dac_sport].advance_stereo32(*live.frame, true));
  dac_half_plan_ = DacHalfPlan{.boundary = *boundary, .high = *live.frame};
  if (boundary->receive_start != 0) { ++scheduled_dac_boundaries_; }
}

void SharcApplicationIo::advance_dac_half(SerialPeer external, std::uint64_t timestamp) {
  if (!dac_half_plan_) { return; }
  auto &plan = *dac_half_plan_;
  if (!dac_word_routes() || !sports_[dac_sport].stereo32_settled()) {
    throw std::runtime_error("DAC route or SPORT controls changed within a half frame");
  }
  using Stage = SharcStereoWordEvent::Stage;
  if (plan.clock == plan.boundary.receive_start) {
    ++scheduled_dac_boundaries_;
    if (external.observe_dac_word != nullptr) {
      external.observe_dac_word(
          external.owner, {.stage = Stage::start, .high = plan.high}, timestamp);
    }
  }
  if (plan.clock != plan.boundary.complete) {
    ++plan.clock;
    return;
  }
  const auto word = sports_[dac_sport].advance_stereo32(plan.high, false);
  ++scheduled_dac_boundaries_;
  if (external.observe_dac_word != nullptr) {
    external.observe_dac_word(external.owner, word, timestamp);
  }
  dac_half_plan_.reset();
}

void SharcApplicationIo::advance_paired_dma(SharcApplicationIo &peer) {
  if (!serial_dma_ || !peer.serial_dma_ || memory_.active() || peer.memory_.active()) {
    throw std::logic_error("SHARC paired DMA requires owned idle memory");
  }
  serial_dma_->tick();
  peer.serial_dma_->tick();
}

std::uint32_t SharcApplicationIo::quiet_word_control_prefix(const SharcApplicationIo &peer,
                                                            std::uint32_t limit) const {
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  const auto before_sample = [&](unsigned int unit) -> std::uint32_t {
    const auto now = pcg_.signals(unit).clock;
    if (word_pcg_[unit].clock == false && now == true) { return 0; }
    const auto wave = pcg_.settled_edges(unit, false);
    const auto next = wave ? source_clock_->sample_of(*wave, true, 0) : std::nullopt;
    return next ? static_cast<std::uint32_t>(std::min<std::uint64_t>(limit, *next)) : 0;
  };
  if (sports_[dac_sport].word_control_sample_pending()) { limit = before_sample(pcg_a); }
  for (unsigned int port = 0; port < sport_count; ++port) {
    if ((port != dac_sport && sports_[port].word_control_sample_pending()) ||
        peer.sports_[port].word_control_sample_pending()) {
      return before_sample(pcg_b);
    }
  }
  return limit;
}

void SharcApplicationIo::sample_word_control_clocks(SharcApplicationIo &peer,
                                                    const std::array<SharcPcgSignals, 2> &live) {
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  const auto sample = [&](SharcSport &sport, unsigned int unit) {
    if (sport.word_control_sample_pending() && word_pcg_[unit].clock == false &&
        live[unit].clock == true) {
      sport.advance_sclk(1);
    }
  };
  for (unsigned int port = 0; port < sport_count; ++port) {
    sample(sports_[port], port == dac_sport ? pcg_a : pcg_b);
    sample(peer.sports_[port], pcg_b);
  }
}

void SharcApplicationIo::advance_word_serial(SharcApplicationIo &peer,
                                             SerialPeer external,
                                             std::uint64_t timestamp) try {
  constexpr unsigned int unconnected_sport = 3;
  if ((!tdm_words_enabled_ || tdm_word_route_dirty_ || peer.tdm_word_route_dirty_) &&
      !tdm_timing_pads(peer)) {
    throw std::runtime_error("Unsupported PCG B timing pads for the inter-DSP SPORT link");
  }
  require_dac_word_route();
  if (!sports_[unconnected_sport].serial_disabled()) {
    throw std::runtime_error("DSP0 SPORT3 became active without a direct board route");
  }
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  const auto previous = word_pcg_[pcg_b];
  const std::array live{pcg_.signals(pcg_a), pcg_.signals(pcg_b)};
  sample_word_control_clocks(peer, live);
  begin_tdm_frame(peer, live[pcg_b]);
  begin_dac_half(live[pcg_a]);
  word_pcg_ = live;
  drive_tdm_words(peer);
  advance_dac_half(external, timestamp);
  exchange_mcasp_word(external, previous);
  sample_tdm_words(peer);
  advance_paired_dma(peer);
  advance_source_clock(power_.enabled(SharcClockGate::dai));
  peer.advance_source_clock(peer.power_.enabled(SharcClockGate::dai));
} catch (const std::exception &error) {

  std::ostringstream message;
  message << "Direct SHARC serial transfer at board clock " << timestamp << std::hex
          << ", DSP0 PC 0x" << memory_.pc() << ", DSP1 PC 0x" << peer.memory_.pc() << ": "
          << error.what();
  throw std::runtime_error(message.str());
}

void SharcApplicationIo::advance_serial_with(SharcApplicationIo &peer,
                                             SerialPeer external,
                                             std::uint64_t timestamp) {
  if (!serial_dma_ || !peer.serial_dma_) {
    throw std::logic_error("Both SHARC serial DMA fabrics must be active");
  }
  if (memory_.active() || peer.memory_.active()) {
    throw std::logic_error("SHARC serial exchange during an active memory transaction");
  }
  if (external.word_transport) {
    advance_word_serial(peer, external, timestamp);
    return;
  }
  ++reference_serial_dispatches_;
  update_dac_word_route(external);
  update_tdm_link(peer, external.trace);
  const bool dac_words = external.observe_dac_word != nullptr;
  const auto *dac = dac_words && dac_word_phase_ != DacWordPhase::detached ? &external : nullptr;
  if (dac_words && dac == nullptr) {
    // At attachment the receiver knows only the current level. Its first
    // subsequent sample establishes a phase before accepting a full half.
    dac_word_phase_ = DacWordPhase::acquire;
  }
  route_pcg_outputs();
  peer.route_pcg_outputs();
  sample_serial_pads(peer, {}, external.trace, timestamp, 0);
  sample_sport_clocks();
  peer.sample_sport_clocks();

  observe_sports(true, dac, timestamp);
  advance_dac_boundary(external, timestamp);
  peer.observe_sports(true);
  route_sport_outputs();
  peer.route_sport_outputs();
  if (external.observe_dac != nullptr) {
    external.observe_dac(external.owner, dac_pins(), timestamp);
  }
  sample_serial_pads(peer,
                     external.observe(external.owner, peer.external_serial_lines()),
                     external.trace,
                     timestamp,
                     1);
  observe_sports(false);
  peer.observe_sports(false);

  advance_paired_dma(peer);
  // The shared serial event owns the source clocks after the DMA handoff.
  advance_source_clock(power_.enabled(SharcClockGate::dai));
  peer.advance_source_clock(peer.power_.enabled(SharcClockGate::dai));
  advance_tdm_clock(1);
}

}
