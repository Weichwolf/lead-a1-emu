// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/board/sharc_serial_timing.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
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
#include <cstdint>
#include <exception>
#include <ios>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int transport1_pb05 = 4;
constexpr unsigned int transport1_pb06 = 5;
constexpr unsigned int pcg_timing_source = 28;
constexpr unsigned int pcg_pin_clock_source = 0x38;
constexpr unsigned int pcg_pin_frame_source = 0x3a;
constexpr unsigned int sport_data_source = 0x14;
constexpr unsigned int sport_enable_source = 0x0a;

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

SharcApplicationIo::Outgoing SharcApplicationIo::load_transmit(bool starts_frame, bool host) {
  constexpr unsigned host_tx = 2;
  Outgoing words{
      .starts_frame = starts_frame, .peer = sports_[0].begin_tdm_slot(starts_frame), .host = {}};
  if (host) { words.host = sports_[host_tx].begin_tdm_slot(starts_frame).front(); }
  return words;
}

SharcApplicationIo::Outgoing SharcApplicationIo::take_transmit(bool starts_frame, bool host) {
  if (completed_slot_) { return completed_slot_->output; }
  if (!outgoing_) { return load_transmit(starts_frame, host); }
  if (starts_frame != outgoing_->starts_frame) {
    throw std::logic_error("Staged TDM launch crossed a frame boundary");
  }
  const auto words = *outgoing_;
  outgoing_.reset();
  return words;
}

void SharcApplicationIo::latch_word(const SharcTdmWords &words, bool starts_frame) {
  if (incoming_) { throw std::logic_error("Outstanding TDM receive word"); }
  if (!completed_slot_) {
    incoming_ = {.peer = words, .starts_frame = starts_frame};
    return;
  }
  if (starts_frame != completed_slot_->input.starts_frame || completed_slot_->input.peer != words) {
    throw std::logic_error("Buffered TDM input changed before publication");
  }
  incoming_ = completed_slot_->input;
  if (buffered_head_ < buffered_end_) {
    completed_slot_ = subsequent_.at(buffered_head_++);
  } else {
    completed_slot_.reset();
    buffered_head_ = buffered_end_ = 0;
  }
}

void SharcApplicationIo::begin_receive() {
  if (!incoming_) { throw std::logic_error("TDM receive requires a latched word"); }
  if (incoming_->state != Incoming::State::latched) { return; }
  constexpr unsigned receiver = 1;
  constexpr unsigned host_rx = 3;
  static_cast<void>(sports_[receiver].begin_tdm_slot(incoming_->starts_frame));
  if (incoming_->host) {
    static_cast<void>(sports_[host_rx].begin_tdm_slot(incoming_->starts_frame));
  }
  incoming_->state = Incoming::State::receiving;
}

void SharcApplicationIo::commit_word() {
  if (!incoming_ || incoming_->state == Incoming::State::committed) {
    throw std::logic_error("TDM completion requires an uncommitted word");
  }
  begin_receive();
  constexpr unsigned receiver = 1;
  constexpr unsigned host_tx = 2;
  constexpr unsigned host_rx = 3;
  sports_[0].complete_tdm_slot();
  if (incoming_->host) { sports_[host_tx].complete_tdm_slot(); }
  sports_[receiver].complete_tdm_slot(incoming_->peer);
  if (incoming_->host) { sports_[host_rx].complete_tdm_slot({incoming_->host, {}}); }
  incoming_->state = Incoming::State::committed;
}

void SharcApplicationIo::retire_word() {
  if (!incoming_) { throw std::logic_error("TDM word completion lost its transmitter"); }
  if (incoming_->state != Incoming::State::committed) { commit_word(); }
  incoming_.reset();
}

bool SharcApplicationIo::serial_clock_running() const {
  return source_clock_ && power_.enabled(SharcClockGate::dai) && pcg_.signals(1).clock.has_value();
}

std::optional<bool> SharcApplicationIo::published_mcasp_clock() const noexcept {
  constexpr unsigned int pcg_b = 1;
  return word_pcg_[pcg_b].clock;
}

std::optional<std::uint32_t>
SharcApplicationIo::mcasp_word_publication_in(unsigned private_words) const {
  constexpr unsigned int pcg_b = 1;
  constexpr auto limit = std::numeric_limits<std::uint32_t>::max();
  constexpr auto slots = PairedTdmFrame::slots;
  std::uint32_t start{};
  if (paired_tdm_frame_) {
    const auto &frame = *paired_tdm_frame_;
    const auto remaining = slots - frame.slot;
    if (private_words < remaining) {
      const auto &word = frame.boundaries[frame.slot + private_words];
      const auto next = frame.clock <= word.transmit_start ? word.transmit_start : word.complete;
      return next - frame.clock;
    }
    start = frame.next_frame - frame.clock;
    private_words -= remaining;
  } else {
    if (!tdm_words_enabled_ || tdm_word_route_dirty_) { return {}; }
    start = quiet_frame_prefix(pcg_b, true, limit);
  }
  // Project whole frames directly from the settled source. An uncertain
  // phase limits the ARM to the first upcoming frame boundary.
  if (private_words >= slots) {
    if (start == 0 || !source_clock_) { return start; }
    const auto sync = pcg_.settled_edges(pcg_b, true);
    if (!sync || source_clock_->sample_of(*sync, true, 0) != start) { return start; }
    const auto next = source_clock_->sample_of(*sync, true, private_words / slots);
    if (!next || *next > limit) { return start; }
    start = static_cast<std::uint32_t>(*next);
    private_words %= slots;
  }
  return private_words == 0 ? start : word_limit(private_words, Stream::tdm, start, limit);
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
  dma_trace_ = trace;
  serial_dma_->memory_bus().trace_completions(trace);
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

void SharcApplicationIo::receive_cs3_word(std::uint32_t word) {
  if (memory_.active()) { throw std::logic_error("CS3 word during a SHARC transaction"); }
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
    throw std::runtime_error("The live PDAP routes do not select CS3 word acquisition");
  }
  pdap_.receive_dai_word(word);
}

void SharcApplicationIo::require_dac_word_route() const {
  if (!dac_word_routes()) {
    throw std::runtime_error("Unsupported DAC word route from transport 0 SPORT2 and PCG A");
  }
}

namespace {
using FrameWords = std::array<SharcSerialWordBoundary, SharcWordExchange::slots>;

std::optional<std::uint32_t> project_frame(const SharcSourceClock &source,
                                           const SharcPcg &pcg,
                                           std::uint32_t start,
                                           FrameWords &words) {
  constexpr unsigned pcg_b = 1;
  if (!pcg.signals(pcg_b).clock.has_value()) { return {}; }
  auto clock = pcg.settled_edges(pcg_b, false);
  const auto sync = pcg.settled_edges(pcg_b, true);
  if (!clock || !sync) { return {}; }
  if (start != 0) {
    // All offsets use the live cursor. Restrict the receive sequence to the
    // upcoming frame while retaining the original transmit timestamps.
    if (source.sample_of(*sync, true, 0) != start) { return {}; }
    const auto prior = source.samples_of(*clock, false, start + 1);
    if (!prior) { return {}; }
    const auto first = clock->first_falling + (std::uint64_t{*prior} * clock->spacing);
    if (first > std::numeric_limits<std::uint32_t>::max()) { return {}; }
    clock->first_falling = static_cast<std::uint32_t>(first);
  }
  const auto next = source.sample_of(*sync, true, static_cast<unsigned>(start != 0));
  if (!next || *next > std::numeric_limits<std::uint32_t>::max()) { return {}; }
  const auto window = static_cast<std::uint32_t>(*next);
  for (unsigned slot = 0; slot < words.size(); ++slot) {
    const auto word =
        sharc_serial_word_boundary(source, *clock, window, false, SharcWordExchange::slots, slot);
    if (!word) { return {}; }
    words[slot] = *word;
  }
  words.front().transmit_start = start;
  return window;
}
}

std::optional<SharcApplicationIo::PairedTdmFrame>
SharcApplicationIo::project_paired_tdm_frame() const {
  if (!source_clock_) { return {}; }
  PairedTdmFrame plan;
  const auto end = project_frame(*source_clock_, pcg_, 0, plan.boundaries);
  if (!end) { return {}; }
  plan.next_frame = *end;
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
  if (peer.word_route_ == WordRoute::mcasp) { return true; }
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

void SharcApplicationIo::remember_word_routes(SharcApplicationIo &peer) {
  // Called after validating the TDM, DAC and McASP routes. The dirty flags
  // stay set while a write is in flight, even if the old route still works.
  // FIFO and DMA progress do not alter settled serial control samples.
  if (tdm_word_route_dirty_ || peer.tdm_word_route_dirty_ ||
      !sports_[dac_sport].stereo32_settled() ||
      std::ranges::any_of(sports_, &SharcSport::word_control_sample_pending) ||
      std::ranges::any_of(peer.sports_, &SharcSport::word_control_sample_pending)) {
    return;
  }
  word_route_ = WordRoute::dac;
  peer.word_route_ = WordRoute::mcasp;
}

void SharcApplicationIo::drive_tdm_words(SharcApplicationIo &peer) {
  if (!paired_tdm_frame_) { return; }
  auto &plan = *paired_tdm_frame_;
  validate_tdm_link_routes(peer);
  const auto word = plan.boundaries.at(plan.slot);
  if (!mcasp_word_routes(peer)) {
    throw std::runtime_error("The DSP1 SPORT route to McASP changed in a direct TDM frame");
  }
  if (!settled_word_link(peer)) { remember_word_routes(peer); }
  if (plan.clock == word.transmit_start) {
    const auto first = take_transmit(plan.slot == 0, false);
    const auto second = peer.take_transmit(plan.slot == 0, true);
    latch_word(second.peer, plan.slot == 0);
    peer.latch_word(first.peer, plan.slot == 0);
    plan.dsp_to_mcasp = second.host;
  }
}

void SharcApplicationIo::exchange_mcasp_word(WordPeer external, SharcPcgSignals previous_timing) {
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
  if (plan.clock == word.transmit_start) {
    if (!peer.incoming_) { throw std::logic_error("Missing host TDM receiver"); }
    if (peer.incoming_->state == Incoming::State::committed &&
        peer.incoming_->host != plan.mcasp_to_dsp) {
      throw std::logic_error("Buffered McASP word changed before publication");
    }
    peer.incoming_->host = plan.mcasp_to_dsp;
  }
  if (plan.clock == word.receive_start) {
    begin_receive();
    peer.begin_receive();
  }
  if (plan.clock == word.complete) {
    retire_word();
    peer.retire_word();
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
  const std::array deadlines{word.transmit_start, word.complete};
  const auto *const next =
      std::ranges::find_if(deadlines, [&](auto deadline) { return deadline >= plan.clock; });
  if (next == deadlines.end()) { throw std::logic_error("Lost direct TDM quiet deadline"); }
  return std::min(limit, *next - plan.clock);
}

std::uint32_t SharcApplicationIo::stable_link_prefix(const SharcApplicationIo &peer,
                                                     WordPeer external,
                                                     std::uint32_t limit) const {
  constexpr unsigned int unused_first_sport = 3;
  const bool settled = settled_word_link(peer);
  if (!serial_dma_ || !peer.serial_dma_ || !source_clock_ || !peer.source_clock_ ||
      tdm_word_route_dirty_ || peer.tdm_word_route_dirty_ || external.mcasp_quiet == nullptr ||
      external.mcasp_clock == nullptr || !tdm_words_enabled_ ||
      !power_.enabled(SharcClockGate::dai) || !peer.power_.enabled(SharcClockGate::dai) ||
      (!settled &&
       (!mcasp_word_routes(peer) || !dac_word_routes() || !sports_[dac_sport].stereo32_settled() ||
        !sports_[unused_first_sport].serial_disabled()))) {
    return 0;
  }
  if (!external.mcasp_quiet(external.owner)) {
    constexpr unsigned int pcg_b = 1;
    if (external.mcasp_waiting_for_rise == nullptr ||
        !external.mcasp_waiting_for_rise(external.owner)) {
      return 0;
    }
    limit = static_cast<std::uint32_t>(
        std::min<std::uint64_t>(limit, before_word_control_sample(pcg_b)));
  }
  return settled ? limit : quiet_word_control_prefix(peer, limit);
}

std::uint32_t SharcApplicationIo::quiet_link_clocks(const SharcApplicationIo &peer,
                                                    WordPeer external,
                                                    std::uint32_t limit) const {
  return next_word_in(peer, external, limit).value_or(0);
}

std::optional<std::uint32_t> SharcApplicationIo::next_word_in(const SharcApplicationIo &peer,
                                                              WordPeer external,
                                                              std::uint32_t limit) const {
  const auto stable = stable_link_prefix(peer, external, limit);
  if (stable == 0) { return {}; }
  return quiet_tdm_word_prefix(quiet_dac_word_prefix(stable));
}

SharcApplicationIo::OwnerSpans
SharcApplicationIo::owner_spans(const SharcApplicationIo &peer,
                                WordPeer external,
                                std::uint32_t limit,
                                std::optional<std::uint32_t> host_word,
                                SharcWordExchange *exchange) const {
  const auto stable = stable_link_prefix(peer, external, limit);
  if (stable == 0) { return {}; }
  constexpr unsigned pcg_a = 0;
  const auto half = dac_half_plan_
                        ? std::min(stable, dac_half_plan_->next_half - dac_half_plan_->clock)
                        : quiet_frame_prefix(pcg_a, false, stable);
  const auto stereo = word_limit(1, Stream::stereo, half, stable);
  // A prior interval may already own the next launch. Drain its immutable
  // records before granting another frame segment.
  const auto queued = [](const SharcApplicationIo &io) {
    return io.completed_slot_ && (io.incoming_ || io.buffered_head_ != io.buffered_end_);
  };
  if (queued(*this) || queued(peer)) {
    const auto prefix = quiet_tdm_word_prefix(quiet_dac_word_prefix(stable));
    return {OwnerSpan{.limit = prefix}, OwnerSpan{.limit = prefix}};
  }
  OwnerSpans spans{tdm_span(peer, external, stereo), tdm_span(peer, external, stable)};
  extend_buffered_slot(spans.front(), peer, stereo, {});
  if (host_word) { extend_buffered_slot(spans.back(), *this, stable, host_word); }
  // DSP0 owns the current stereo completion and the following launch.
  // They may fall in different slots of the same direct exchange.
  auto through = spans.front().limit;
  if (exchange != nullptr && !completed_slot_ && !peer.completed_slot_ &&
      !(incoming_ && (outgoing_ || peer.outgoing_)) &&
      (paired_tdm_frame_ || (!outgoing_ && !peer.outgoing_))) {
    plan_exchange(*exchange, spans, external, stereo);
    if (exchange->size() != 0) { through = exchange->limit(); }
  }
  if (dac_half_plan_ && !completed_stereo_) {
    const auto offset = dac_half_plan_->boundary.complete - dac_half_plan_->clock;
    if (offset < through) { spans.front().stereo_completion = offset; }
  }
  if (half < through) { spans.front().stereo_start = half; }
  return spans;
}

void SharcApplicationIo::plan_exchange(SharcWordExchange &exchange,
                                       const OwnerSpans &spans,
                                       WordPeer external,
                                       std::uint32_t limit) const {
  if (external.buffered_host == nullptr || spans.front().limit != spans.back().limit ||
      spans.front().limit >= limit) {
    return;
  }
  // An upcoming frame can use the same direct exchange as an open frame.
  // The publisher retains the cursor until both DMA owners return.
  PairedTdmFrame upcoming;
  const auto *frame = &upcoming;
  unsigned first{};
  if (paired_tdm_frame_) {
    if (!spans.front().completion || !spans.back().completion) { return; }
    frame = &*paired_tdm_frame_;
    first = frame->slot + 1;
  } else {
    const auto transmit = spans.front().transmit;
    if (!spans.front().starts_frame || !spans.back().starts_frame || !source_clock_ || !transmit ||
        transmit != spans.back().transmit) {
      return;
    }
    const auto start = *transmit;
    const auto end = project_frame(*source_clock_, pcg_, start, upcoming.boundaries);
    if (!end || upcoming.boundaries.front().complete != spans.front().limit) { return; }
    upcoming.next_frame = *end;
  }
  for (auto slot = first; slot < PairedTdmFrame::slots; ++slot) {
    const auto &word = frame->boundaries.at(slot);
    const auto complete = word.complete - frame->clock;
    if (complete >= limit) { break; }
    const auto host = external.buffered_host(external.owner, slot - frame->slot);
    if (!host) { break; }
    const bool last = slot + 1 == PairedTdmFrame::slots;
    const auto end = last ? frame->next_frame : frame->boundaries.at(slot + 1).complete;
    const auto launch = last ? limit : frame->boundaries.at(slot + 1).transmit_start - frame->clock;
    exchange.append({.launch = word.transmit_start - frame->clock,
                     .complete = complete,
                     .host = *host,
                     .next_launch = launch < limit ? std::optional{launch} : std::nullopt},
                    std::min(limit, end - frame->clock));
  }
}

std::optional<SharcTdmWords> SharcApplicationIo::pending_transmit_words() const {
  // A completed slot precedes any subsequent launch staged by this owner.
  if (completed_slot_) { return completed_slot_->output.peer; }
  if (outgoing_) { return outgoing_->peer; }
  return sports_[0].buffered_tdm_slot();
}

void SharcApplicationIo::extend_buffered_slot(OwnerSpan &span,
                                              const SharcApplicationIo &sender,
                                              std::uint32_t stable,
                                              std::optional<std::uint32_t> host) const {
  if (!paired_tdm_frame_ || !span.transmit || span.completion || span.limit >= stable) { return; }
  const auto &frame = *paired_tdm_frame_;
  // An occupied transmit buffer is immutable until launch. Keep the
  // completed pair for the link and allow the next local refill to issue.
  const auto words = sender.pending_transmit_words();
  if (!words) { return; }
  span.buffered = {.peer = *words, .host = host};
  span.completion = span.limit;
  if (frame.slot + 1 == PairedTdmFrame::slots) {
    span.limit = std::min(stable, frame.next_frame - frame.clock);
    return;
  }
  const auto &next = frame.boundaries.at(frame.slot + 1);
  span.limit = std::min(stable, next.complete - frame.clock);
  const auto launch = next.transmit_start - frame.clock;
  if (launch < span.limit) { span.following_transmit = launch; }
}

// A sender owns its DMA refill at launch. Only the completed input requires
// the peer. Project that deadline from the settled divider in one operation.
std::uint32_t SharcApplicationIo::word_limit(unsigned words,
                                             Stream stream,
                                             std::uint32_t start,
                                             std::uint32_t limit) const {
  if (start >= limit || !source_clock_) { return start; }
  const bool stereo = stream == Stream::stereo;
  const unsigned unit = stereo ? 0U : 1U;
  const auto before = word_pcg_.at(unit);
  const auto now = pcg_.signals(unit);
  if (!before.frame || !now.frame || !before.clock || !now.clock ||
      (start == 0 && (before.frame == now.frame || (!stereo && !*now.frame)))) {
    return start;
  }
  const auto clock = pcg_.settled_edges(unit, false);
  if (!clock || !pcg_.settled_edges(unit, true)) { return start; }
  // Stereo includes a rising sample on the frame boundary. TDM receives
  // its first falling sample strictly after the frame starts.
  const auto prior = source_clock_->samples_of(*clock, stereo, stereo ? start : start + 1);
  if (!prior) { return start; }
  const bool current_sample = stereo && start == 0 && !*before.clock && *now.clock;
  constexpr unsigned word_bits = 32;
  const auto last_sample = (words * word_bits) - 1;
  const auto complete = source_clock_->sample_of(
      *clock, stereo, *prior + last_sample - static_cast<unsigned>(current_sample));
  if (!complete || *complete <= start) { return start; }
  return static_cast<std::uint32_t>(std::min<std::uint64_t>(limit, *complete));
}

SharcApplicationIo::OwnerSpan SharcApplicationIo::tdm_span(const SharcApplicationIo &peer,
                                                           WordPeer external,
                                                           std::uint32_t stable) const {
  if (stable == 0) { return {}; }
  if (!paired_tdm_frame_ && external.mcasp_quiet(external.owner)) {
    constexpr unsigned pcg_b = 1;
    const auto start = quiet_frame_prefix(pcg_b, true, stable);
    const auto end = word_limit(1, Stream::tdm, start, stable);
    if (start < end) { return {.limit = end, .transmit = start, .starts_frame = true}; }
    return {.limit = start};
  }
  if (paired_tdm_frame_ && external.mcasp_quiet(external.owner)) {
    const auto &frame = *paired_tdm_frame_;
    const auto &word = frame.boundaries.at(frame.slot);
    if (frame.slot != 0 && frame.clock <= word.transmit_start &&
        word.transmit_start - frame.clock < stable) {
      return {.limit = std::min(stable, word.complete - frame.clock),
              .transmit = word.transmit_start - frame.clock};
    }
    // Both receive buffers are immutable once the senders and McASP have
    // published the current word. Continue up to the next unknown input.
    if (incoming_ && peer.incoming_ && frame.clock <= word.complete &&
        word.complete - frame.clock < stable) {
      if (frame.slot + 1 == PairedTdmFrame::slots) {
        return {.limit = std::min(stable, frame.next_frame - frame.clock),
                .completion = word.complete - frame.clock};
      }
      const auto &next = frame.boundaries.at(frame.slot + 1);
      const auto end = std::min(stable, next.complete - frame.clock);
      const auto launch = next.transmit_start - frame.clock;
      return {.limit = end,
              .transmit = launch < end ? std::optional{launch} : std::nullopt,
              .completion = word.complete - frame.clock};
    }
  }
  return {.limit = quiet_tdm_word_prefix(stable)};
}

std::uint32_t SharcApplicationIo::quiet_word_serial_clocks(const SharcApplicationIo &peer,
                                                           WordPeer external,
                                                           std::uint32_t limit) const {
  const auto link = quiet_link_clocks(peer, external, limit);
  return link == 0 ? 0 : peer.next_local_dma(next_local_dma(link));
}

bool SharcApplicationIo::advance_quiet_words(SharcApplicationIo &peer,
                                             WordPeer external,
                                             std::uint32_t clocks) {
  if (clocks == 0 || quiet_word_serial_clocks(peer, external, clocks) != clocks) { return false; }
  age_quiet_word_serial(peer, clocks);
  return true;
}

void SharcApplicationIo::age_quiet_word_serial(SharcApplicationIo &peer, std::uint32_t clocks) {
  if (!age_dma(clocks) || !peer.age_dma(clocks)) {
    throw std::logic_error("The admitted DMA interval changed before publication");
  }
  advance_quiet_link(peer, clocks);
}

std::uint32_t SharcApplicationIo::advance_dma_prefix(SharcApplicationIo &peer,
                                                     std::uint32_t limit) {
  const auto clocks = peer.dma_prefix(dma_prefix(limit));
  if (clocks != 0 && (!age_dma(clocks) || !peer.age_dma(clocks))) {
    throw std::logic_error("SHARC DMA changed during publication");
  }
  return clocks;
}

void SharcApplicationIo::advance_quiet_link(SharcApplicationIo &peer, std::uint32_t clocks) {
  if (clocks == 0 || !source_clock_ || !peer.source_clock_ ||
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
  if (paired_tdm_frame_) {
    auto &plan = *paired_tdm_frame_;
    const auto start = plan.boundaries.at(plan.slot).receive_start;
    // RX owns a partial word locally. Materialize its status before the next
    // register observation. Only completion publishes data to DMA.
    if (plan.clock <= start && start - plan.clock < clocks) {
      begin_receive();
      peer.begin_receive();
    }
    plan.clock += clocks;
  }
}

bool SharcApplicationIo::dac_word_routes() const {
  if (word_route_ == WordRoute::dac) { return true; }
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
  if (staged_stereo_phase_) {
    if (*staged_stereo_phase_ != *live.frame) {
      throw std::logic_error("Staged stereo launch changed phase before publication");
    }
    staged_stereo_phase_.reset();
  } else {
    static_cast<void>(sports_[dac_sport].advance_stereo32(*live.frame, true));
  }
  dac_half_plan_ = DacHalfPlan{
      .boundary = *boundary, .next_half = static_cast<std::uint32_t>(*next), .high = *live.frame};
  if (boundary->receive_start != 0) { ++scheduled_dac_boundaries_; }
}

void SharcApplicationIo::advance_dac_half(WordPeer external, std::uint64_t timestamp) {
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
  const auto word = completed_stereo_ ? *completed_stereo_
                                      : sports_[dac_sport].advance_stereo32(plan.high, false);
  if (word.high != plan.high) {
    throw std::logic_error("Stereo DMA phase changed before publication");
  }
  completed_stereo_.reset();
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
  publish_dma();
  peer.publish_dma();
}

std::uint32_t SharcApplicationIo::next_local_dma(std::uint32_t limit) const {
  if (!serial_dma_) { throw std::logic_error("SHARC DMA requires an active fabric"); }
  if (dma_interrupt_) { return std::min(limit, dma_ahead_ - 1); }
  const auto offset = dma_ahead_;
  if (offset >= limit) { return limit; }
  return offset + static_cast<std::uint32_t>(serial_dma_->quiet_prefix(limit - offset));
}

std::optional<SharcDmaFabric::LocalGrant> SharcApplicationIo::local_grant() const {
  if (!serial_dma_ || !can_continue_dma()) { return {}; }
  return serial_dma_->local_grant();
}

SharcApplicationIo::LocalEvent SharcApplicationIo::next_local_event(OwnerSpan span) const {
  auto event = next_tdm_event(span);
  if (span.stereo_completion && !completed_stereo_ && *span.stereo_completion <= event.offset) {
    const auto offset = *span.stereo_completion;
    if (offset < event.offset) { event = {.offset = offset}; }
    event.stereo = true;
  }
  if (span.stereo_start && !staged_stereo_phase_ && *span.stereo_start <= event.offset) {
    const auto offset = *span.stereo_start;
    if (offset < event.offset) { event = {.offset = offset}; }
    event.stereo_start = true;
  }
  return event;
}

SharcApplicationIo::LocalEvent SharcApplicationIo::next_tdm_event(const OwnerSpan &span) const {
  LocalEvent event{.offset = next_local_dma(span.limit)};
  if (completed_slot_) {
    if (span.following_transmit && *span.following_transmit <= event.offset && !outgoing_) {
      return {.offset = *span.following_transmit, .kind = LocalEvent::Kind::transmit};
    }
    return event;
  }
  if (span.transmit && *span.transmit <= event.offset && !outgoing_) {
    event = {.offset = *span.transmit,
             .kind = LocalEvent::Kind::transmit,
             .starts_frame = span.starts_frame};
  }
  if (span.buffered && span.completion && *span.completion <= event.offset && outgoing_) {
    return {.offset = *span.completion,
            .kind = LocalEvent::Kind::completion,
            .buffered = span.buffered};
  }
  if (span.completion && *span.completion <= event.offset && incoming_ &&
      incoming_->state != Incoming::State::committed) {
    event = {.offset = *span.completion, .kind = LocalEvent::Kind::completion};
  }
  return event;
}

const SharcTdmWords &SharcApplicationIo::launched_words() const {
  if (!outgoing_) { throw std::logic_error("Missing direct SHARC transmit words"); }
  return outgoing_->peer;
}

void SharcApplicationIo::complete_buffered(BufferedInput input) {
  if (!outgoing_ || (incoming_ && incoming_->state != Incoming::State::committed)) {
    throw std::logic_error("Invalid buffered TDM slot");
  }
  const auto previous = incoming_;
  incoming_ = {.peer = input.peer, .host = input.host, .starts_frame = outgoing_->starts_frame};
  commit_word();
  const CompletedSlot slot{.output = *outgoing_, .input = *incoming_};
  if (completed_slot_) {
    subsequent_.at(buffered_end_++) = slot;
  } else {
    completed_slot_ = slot;
  }
  incoming_ = previous;
  outgoing_.reset();
}

void SharcApplicationIo::process_local_dma(LocalEvent event, unsigned transport) {
  const auto offset = event.offset;
  if (!serial_dma_) { throw std::logic_error("SHARC DMA requires an active fabric"); }
  const auto first = dma_ahead_;
  if (!can_continue_dma() || offset < first || !serial_dma_->advance_idle(offset - first)) {
    throw std::logic_error("Invalid private SHARC DMA interval");
  }
  if (event.stereo_start) {
    const auto phase = word_pcg_[0].frame;
    if (transport != 0 || staged_stereo_phase_ || !phase ||
        (dac_half_plan_ && !completed_stereo_)) {
      throw std::logic_error("Invalid private stereo launch");
    }
    const bool high = !*phase;
    static_cast<void>(sports_[dac_sport].advance_stereo32(high, true));
    staged_stereo_phase_ = high;
  }
  if (event.stereo) {
    if (transport != 0 || !dac_half_plan_ || completed_stereo_ ||
        dac_half_plan_->boundary.complete - dac_half_plan_->clock != offset) {
      throw std::logic_error("Invalid private stereo completion");
    }
    completed_stereo_ = sports_[dac_sport].advance_stereo32(dac_half_plan_->high, false);
  }
  if (event.buffered) {
    complete_buffered(*event.buffered);
  } else if (event.kind == LocalEvent::Kind::completion) {
    commit_word();
  }
  if (event.kind == LocalEvent::Kind::transmit) {
    if (outgoing_) { throw std::logic_error("TDM transmit buffer still owned by the link"); }
    outgoing_ = load_transmit(event.starts_frame, transport == 1);
  }
  dma_ahead_ = offset + 1;
  if (dma_trace_.observe == nullptr) {
    serial_dma_->deliver_event();
    return;
  }
  // A new native interval can append while an observer still owns the
  // earlier completions. All offsets share the oldest outstanding origin.
  auto &publication = dma_events_[(dma_head_ + dma_count_) % dma_capacity];
  publication = {.offset = dma_consumed_ + offset};
  auto &bus = serial_dma_->memory_bus();
  bus.trace_completions({.owner = &publication,
                         .observe = [](void *context,
                                       SharcMemoryMaster master,
                                       const SharcMemoryRequest &request,
                                       std::uint64_t value) noexcept {
                           auto &record = *static_cast<DmaPublication *>(context);
                           record.master = master;
                           record.request = request;
                           record.value = value;
                         }});
  serial_dma_->deliver_event();
  bus.trace_completions(dma_trace_);
  if (publication.request) { ++dma_count_; }
}

std::uint32_t SharcApplicationIo::dma_prefix(std::uint32_t limit) const {
  if (dma_count_ == 0) { return next_local_dma(limit); }
  return static_cast<std::uint32_t>(
      std::min<std::uint64_t>(limit, dma_events_[dma_head_].offset - dma_consumed_));
}

bool SharcApplicationIo::age_dma(std::uint32_t clocks) {
  if (!serial_dma_) { throw std::logic_error("SHARC DMA requires an active fabric"); }
  if (dma_count_ != 0 && dma_prefix(clocks) != clocks) { return false; }
  const auto retired = std::min(clocks, dma_ahead_);
  if (clocks > retired && !serial_dma_->advance_idle(clocks - retired)) { return false; }
  dma_ahead_ -= retired;
  if (dma_count_ != 0) { dma_consumed_ += retired; }
  return true;
}

void SharcApplicationIo::publish_dma() {
  if (!serial_dma_) { throw std::logic_error("SHARC DMA requires an active fabric"); }
  if (dma_ahead_ == 0) {
    serial_dma_->deliver_event();
    return;
  }
  --dma_ahead_;
  if (dma_ahead_ == 0) { dma_interrupt_ = false; }
  if (dma_count_ == 0) { return; }
  const auto &event = dma_events_[dma_head_];
  if (dma_consumed_++ != event.offset) { return; }
  if (!event.request || dma_trace_.observe == nullptr) {
    throw std::logic_error("Missing SHARC DMA completion");
  }
  dma_trace_.observe(dma_trace_.owner, event.master, *event.request, event.value);
  dma_head_ = (dma_head_ + 1) % dma_capacity;
  if (--dma_count_ == 0) {
    dma_head_ = 0;
    dma_consumed_ = 0;
  }
}

std::uint64_t SharcApplicationIo::before_word_control_sample(unsigned int unit) const {
  const auto now = pcg_.signals(unit).clock;
  if (!source_clock_ || !word_pcg_[unit].clock || !now ||
      (word_pcg_[unit].clock == false && now == true)) {
    return 0;
  }
  const auto wave = pcg_.settled_edges(unit, false);
  const auto next = wave ? source_clock_->sample_of(*wave, true, 0) : std::nullopt;
  return next.value_or(0);
}

std::uint32_t SharcApplicationIo::quiet_word_control_prefix(const SharcApplicationIo &peer,
                                                            std::uint32_t limit) const {
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  if (sports_[dac_sport].word_control_sample_pending()) {
    limit = static_cast<std::uint32_t>(
        std::min<std::uint64_t>(limit, before_word_control_sample(pcg_a)));
  }
  for (unsigned int port = 0; port < sport_count; ++port) {
    if ((port != dac_sport && sports_[port].word_control_sample_pending()) ||
        peer.sports_[port].word_control_sample_pending()) {
      return static_cast<std::uint32_t>(
          std::min<std::uint64_t>(limit, before_word_control_sample(pcg_b)));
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
                                             WordPeer external,
                                             std::uint64_t timestamp) try {
  if (!serial_dma_ || !peer.serial_dma_ || memory_.active() || peer.memory_.active()) {
    throw std::logic_error("SHARC word transfer requires idle, bound DMA memory");
  }
  constexpr unsigned int unconnected_sport = 3;
  if ((!tdm_words_enabled_ || tdm_word_route_dirty_ || peer.tdm_word_route_dirty_) &&
      !tdm_timing_pads(peer)) {
    throw std::runtime_error("Unsupported PCG B timing pads for the inter-DSP SPORT link");
  }
  require_dac_word_route();
  if (word_route_ != WordRoute::dac && !sports_[unconnected_sport].serial_disabled()) {
    throw std::runtime_error("DSP0 SPORT3 became active without a direct board route");
  }
  constexpr unsigned int pcg_a = 0;
  constexpr unsigned int pcg_b = 1;
  const auto previous = word_pcg_[pcg_b];
  const std::array live{pcg_.signals(pcg_a), pcg_.signals(pcg_b)};
  if (!settled_word_link(peer)) { sample_word_control_clocks(peer, live); }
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

}
