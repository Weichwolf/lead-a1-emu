// SPDX-License-Identifier: GPL-3.0-only
#include "pcm_pin_reference.hpp"
#include "vi/board/board_trace.hpp"
#include "vi/board/pcm_output.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/peripherals/sharc_dai_pin.hpp"
#include "vi/dsp/peripherals/sharc_dai_timing.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace lead_a1 {
namespace {
constexpr unsigned int pcg_timing_source = 28;
constexpr unsigned int pcg_pin_clock_source = 0x38;
constexpr unsigned int pcg_pin_frame_source = 0x3a;
constexpr unsigned int sport_data_source = 0x14;
constexpr unsigned int tx_port = 0;
constexpr unsigned int rx_port = 1;
constexpr auto sample_offset = SharcTdmClockPhase::clocks_per_bit / 2;
constexpr auto last_sample = SharcTdmClockPhase::clocks_per_word - sample_offset;
constexpr auto slots = SharcTdmClockPhase::clocks_per_frame / SharcTdmClockPhase::clocks_per_word;

constexpr std::array linked_pads{0U, 1U, 2U, 3U, 8U, 9U};
constexpr auto linked_timing_pad_mask = (1U << 2) | (1U << 3);
constexpr std::uint32_t linked_pad_mask = [] {
  std::uint32_t mask{};
  for (const auto pin : linked_pads) { mask |= 1U << pin; }
  return mask;
}();
constexpr unsigned int transport1_pb06 = 5;
constexpr unsigned int transport1_pb05 = 4;

std::optional<bool> pin_level(SharcDaiPinDrive first, SharcDaiPinDrive second, unsigned int pin) {
  const auto mask = 1U << pin;
  const bool high = ((first.high | second.high) & mask) != 0;
  const bool low = ((first.low | second.low) & mask) != 0;
  if (((first.unresolved | second.unresolved) & mask) != 0 || high == low) { return {}; }
  return high;
}

SharcApplicationIo::WordPeer word_endpoint(const SharcApplicationIo::SerialPeer &peer) {
  return {.owner = peer.owner,
          .observe_dac_word = peer.observe_dac_word,
          .mcasp_clock = peer.mcasp_clock,
          .mcasp_word_start = peer.mcasp_word_start,
          .mcasp_word_finish = peer.mcasp_word_finish,
          .mcasp_quiet = peer.mcasp_quiet};
}

bool awaiting_frame(const SharcSport &sport) {
  const auto state = sport.snapshot().serial;
  return !state.frame_active && !state.word_active && !state.pending_frame;
}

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

void SharcApplicationIo::sample_pad(unsigned int pin, std::optional<bool> level) {
  if (pad_levels_.at(pin) == level) { return; }
  dai_clock_.source(pin, level);
  dai_frame_.source(pin, level);
  dai_pin_.source(pin, level);
  dai_data_.source(pin, level);
  pad_levels_[pin] = level;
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

SharcSportLines SharcApplicationIo::external_serial_lines() const {
  // Use transport 1 SPORT0 timing and the direction indicated by the guest SRU.
  const auto drives = dai_pin_.drives(dai_enable_, 1U << transport1_pb05);
  auto lines = sport_lines_.front();
  lines.data = {pin_level(drives, {}, transport1_pb05), std::nullopt};
  return lines;
}

PcmReferencePins SharcApplicationIo::dac_pins() const {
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
  if (external.word_transport) {
    return quiet_word_serial_clocks(peer, word_endpoint(external), limit);
  }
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
  const auto pins = external.observe_dac != nullptr ? dac_pins() : PcmReferencePins{};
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
    advance_word_serial(peer, word_endpoint(external), timestamp);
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

void SharcApplicationIo::update_tdm_link(SharcApplicationIo &peer, BoardTrace trace) {
  if (!tdm_link_) {
    if (trace.observe != nullptr || !source_clock_ || routed_pcg_[1].frame != false) { return; }
    const auto phase = source_clock_->tdm_b_phase(pcg_);
    if (!phase || phase->frame_clock != 0 || phase->bit_clock != 0 || !tdm_link_routes(peer) ||
        !awaiting_frame(sports_[tx_port]) || !awaiting_frame(sports_[rx_port]) ||
        !awaiting_frame(peer.sports_[tx_port]) || !awaiting_frame(peer.sports_[rx_port])) {
      return;
    }
    tdm_link_ = TdmLink{};
    tdm_words_enabled_ = true;
    peer.tdm_words_enabled_ = true;
  }
  if (trace.observe != nullptr) {
    throw std::logic_error("Pin reference attached to an active SHARC TDM word link");
  }
  validate_tdm_link_routes(peer);
  if (tdm_link_->remaining == 0) { service_tdm_deadline(peer); }
}

void SharcApplicationIo::service_tdm_deadline(SharcApplicationIo &peer) {
  if (!tdm_link_ || !source_clock_) { throw std::logic_error("Missing SHARC TDM clock owner"); }
  auto &link = *tdm_link_;
  const auto phase = source_clock_->tdm_b_phase(pcg_);
  const auto slot_clock = link.slot * SharcTdmClockPhase::clocks_per_word;
  const auto now = phase ? phase->frame_clock : SharcTdmClockPhase::clocks_per_frame;
  switch (link.next) {
    case TdmDeadline::transmit: {
      if (now != slot_clock) { throw std::runtime_error("Missed SHARC TDM transmit deadline"); }
      const bool frame_start = link.slot == 0;
      link.outgoing[0] = sports_[tx_port].begin_tdm_slot(frame_start);
      link.outgoing[1] = peer.sports_[tx_port].begin_tdm_slot(frame_start);
      link.remaining = sample_offset;
      link.next = TdmDeadline::receive;
      break;
    }
    case TdmDeadline::receive: {
      if (now != slot_clock + sample_offset) {
        throw std::runtime_error("Missed SHARC TDM receive deadline");
      }
      const bool frame_start = link.slot == 0;
      static_cast<void>(sports_[rx_port].begin_tdm_slot(frame_start));
      static_cast<void>(peer.sports_[rx_port].begin_tdm_slot(frame_start));
      link.remaining = last_sample - sample_offset;
      link.next = TdmDeadline::complete;
      break;
    }
    case TdmDeadline::complete:
      if (now != slot_clock + last_sample) {
        throw std::runtime_error("Missed SHARC TDM completion deadline");
      }
      sports_[tx_port].complete_tdm_slot();
      peer.sports_[tx_port].complete_tdm_slot();
      sports_[rx_port].complete_tdm_slot(link.outgoing[1]);
      peer.sports_[rx_port].complete_tdm_slot(link.outgoing[0]);
      ++scheduled_sport_slots_;
      link.slot = (link.slot + 1U) % slots;
      link.remaining = sample_offset;
      link.next = TdmDeadline::transmit;
      break;
    default: throw std::logic_error("Invalid SHARC TDM deadline");
  }
}

void SharcApplicationIo::advance_tdm_clock(std::uint32_t clocks) {
  if (!tdm_link_) { return; }
  if (clocks > tdm_link_->remaining) { throw std::logic_error("SHARC TDM slot was skipped"); }
  tdm_link_->remaining -= clocks;
}

std::uint32_t SharcApplicationIo::quiet_tdm_samples(const SharcApplicationIo &peer) const {
  if (!tdm_link_) { return std::numeric_limits<std::uint32_t>::max(); }
  return tdm_word_route_dirty_ || peer.tdm_word_route_dirty_ ? 0U : tdm_link_->remaining;
}

std::uint32_t SharcApplicationIo::advance_quiet_application_with(SharcApplicationIo &peer,
                                                                 SerialPeer external,
                                                                 std::uint32_t limit) {
  // This combined operation ages both application owners as well as serial
  // transport. Preserve their IOP delivery boundaries before committing any.
  const auto before_owner = peer.quiet_application_clocks(quiet_application_clocks(limit));
  const auto clocks = advance_quiet_serial_with(peer, external, before_owner);
  if (!advance_quiet_application(clocks) || !peer.advance_quiet_application(clocks)) {
    throw std::logic_error("SHARC application clocks changed after serial admission");
  }
  return clocks;
}

}
