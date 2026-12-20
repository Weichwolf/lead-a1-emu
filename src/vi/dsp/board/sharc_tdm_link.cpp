// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/board_trace.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_source_clock.hpp"
#include "vi/dsp/peripherals/sharc_dai_pin.hpp"
#include "vi/dsp/peripherals/sharc_dai_timing.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr unsigned int tx_port = 0;
constexpr unsigned int rx_port = 1;
constexpr std::array first_receive_pads{0U, 1U};
constexpr std::array second_receive_pads{8U, 9U};
constexpr unsigned int clock_pad = 2;
constexpr unsigned int frame_pad = 3;
constexpr unsigned int pcg_b_timing = 29;
constexpr unsigned int tx_data_source = 20;
constexpr unsigned int tx_enable_source = 10;
constexpr unsigned int drive = 1;
constexpr auto sample_offset = SharcTdmClockPhase::clocks_per_bit / 2;
constexpr auto last_sample = SharcTdmClockPhase::clocks_per_word - sample_offset;
constexpr auto slots = SharcTdmClockPhase::clocks_per_frame / SharcTdmClockPhase::clocks_per_word;

bool matches_link(const SharcSport &sport, bool transmitting) {
  const auto mode = sport.tdm32_mode();
  return mode && mode->slots == slots && mode->channels == 3 &&
         mode->transmitting == transmitting && !mode->rising_sample;
}

bool awaiting_frame(const SharcSport &sport) {
  const auto state = sport.snapshot().serial;
  return !state.frame_active && !state.word_active && !state.pending_frame;
}

}

bool SharcApplicationIo::uses_sport_word_link(unsigned int port) const {
  return tdm_words_enabled_ && (port == tx_port || port == rx_port);
}

bool SharcApplicationIo::tdm_link_pads_exclusive(const std::array<unsigned int, 2> &pads,
                                                 unsigned int data_source) const {
  // The other modeled pad consumers are the B clock/frame, DAC and McASP data.
  constexpr std::array separately_sampled_pads{clock_pad, frame_pad, 4U, 5U};
  for (const auto pin : separately_sampled_pads) {
    if (dai_pin_.may_route_from({.pin = pin, .source = pads[0]}) ||
        dai_pin_.may_route_from({.pin = pin, .source = pads[1]}) ||
        dai_pin_.may_route_from({.pin = pin, .source = data_source})) {
      return false;
    }
  }
  for (auto port = 0U; port < sports_.size(); ++port) {
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    if (dai_clock_.may_route_from(tap, pads[0]) || dai_clock_.may_route_from(tap, pads[1]) ||
        dai_frame_.may_route_from(tap, pads[0]) || dai_frame_.may_route_from(tap, pads[1])) {
      return false;
    }
  }
  return true;
}

bool SharcApplicationIo::tdm_link_endpoint(bool supplies_clock) const {
  if (!matches_link(sports_[tx_port], true) || !matches_link(sports_[rx_port], false)) {
    return false;
  }
  const auto &inputs = supplies_clock ? first_receive_pads : second_receive_pads;
  const auto &outputs = supplies_clock ? second_receive_pads : first_receive_pads;
  const auto clock = supplies_clock ? pcg_b_timing : clock_pad;
  const auto frame = supplies_clock ? pcg_b_timing : frame_pad;
  const auto input_mask = (1U << inputs[0]) | (1U << inputs[1]);
  if (dai_pin_.drives(dai_enable_, input_mask).high_impedance != input_mask) { return false; }
  auto receive_data_mask = 0U;
  for (const auto &sport : sports_) {
    receive_data_mask |= sport.receive_data_channels() << (2 * sport.number());
  }
  for (auto lane = 0U; lane < inputs.size(); ++lane) {
    const auto rx_destination = (2 * rx_port) + lane;
    if (!dai_data_.routes_from(rx_destination, inputs[lane]) ||
        (dai_data_.routed_destinations(inputs[lane]) & receive_data_mask) !=
            (1U << rx_destination) ||
        (dai_data_.routed_destinations(outputs[lane]) & receive_data_mask) != 0 ||
        (dai_data_.routed_destinations(tx_data_source + lane) & receive_data_mask) != 0 ||
        !dai_pin_.routes_from({.pin = outputs[lane], .source = tx_data_source + lane}) ||
        (!dai_enable_.routes_from({.pin = outputs[lane], .source = tx_enable_source + lane}) &&
         !dai_enable_.routes_from({.pin = outputs[lane], .source = drive})) ||
        !tdm_link_pads_exclusive({inputs[lane], outputs[lane]}, tx_data_source + lane)) {
      return false;
    }
  }
  constexpr std::array ports{tx_port, rx_port};
  return std::ranges::all_of(ports, [this, clock, frame](unsigned int port) {
    const SharcDaiTimingTap tap{.word = 0, .field = port};
    return dai_clock_.routes_from(tap, clock) && dai_frame_.routes_from(tap, frame);
  });
}

bool SharcApplicationIo::tdm_link_routes(SharcApplicationIo &peer) const {
  return power_.enabled(SharcClockGate::dai) && peer.power_.enabled(SharcClockGate::dai) &&
         tdm_link_endpoint(true) && peer.tdm_link_endpoint(false);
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

void SharcApplicationIo::validate_tdm_link_routes(SharcApplicationIo &peer) {
  if (tdm_word_route_dirty_ || peer.tdm_word_route_dirty_) {
    if (!tdm_link_routes(peer)) { throw std::runtime_error("Unsupported SHARC TDM word link"); }
    const auto pending = [](const auto &device) {
      return std::ranges::any_of(device.pending,
                                 [](const auto &effect) { return effect.has_value(); });
    };
    const auto unsettled = [&pending](const SharcApplicationIo &io) {
      return !io.iop_.can_advance_idle(0) || io.power_.state().remaining_pclk != 0 ||
             pending(io.dai_pin_.state()) || pending(io.dai_enable_.state()) ||
             pending(io.dai_data_.state()) || pending(io.dai_clock_.state()) ||
             pending(io.dai_frame_.state());
    };
    tdm_word_route_dirty_ = unsettled(*this);
    peer.tdm_word_route_dirty_ = unsettled(peer);
  }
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

}
