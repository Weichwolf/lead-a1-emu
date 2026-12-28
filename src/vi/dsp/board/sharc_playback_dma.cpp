// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_playback_dma.hpp"

#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/peripherals/sharc_sport_dma.hpp"

#include <algorithm>
#include <bit>
#include <stdexcept>

namespace lead_a1 {

SharcPlaybackDma::SharcPlaybackDma(SharcDmaFabric &fabric) : fabric_(fabric) {
  const auto initial = fabric.snapshot();
  const auto mode = initial.arbiter.mode;
  const auto heads = initial.arbiter.heads;
  if (!mode || (*mode && !std::has_single_bit(heads)) || initial.chain ||
      initial.arbiter.transfer || fabric.sports_[3] == nullptr || fabric.sports_[4] != nullptr) {
    throw std::logic_error("Playback requires two SPORT pairs and settled IOD0 selection");
  }
  const auto &bus = initial.memory_bus;
  const auto occupied = [](const auto &entry) { return entry.has_value(); };
  if (std::ranges::any_of(bus.pending, occupied) || std::ranges::any_of(bus.granted, occupied) ||
      bus.carried[0] || bus.carried[1]) {
    throw std::logic_error("Playback entry with outstanding DMA");
  }
  origin_ = bus.clocks;
  rotating_ = *mode;
  if (rotating_) {
    head_ =
        std::min(input + group_width, static_cast<unsigned>(std::countr_zero(heads)) * group_width);
  }
  parity_ = static_cast<unsigned>(bus.next_phase == SharcPeripheralPhase::gap);
  for (unsigned number = 0; number < 4; ++number) {
    const auto base = (number ^ 1U) * 2;
    ports_[base] = &fabric.sports_[number]->dma(SharcSportChannel::a);
    ports_[base + 1] = &fabric.sports_[number]->dma(SharcSportChannel::b);
    port(number);
  }
  if (requests_ != 0) { due_ = 0; }
  external(0);
}

void SharcPlaybackDma::external(Clock first) {
  if (fabric_.pdap_.dma_request()) {
    requests_ |= 1U << input;
    if (selected_ == idle) { due_ = first; }
  }
  if (fabric_.pdap_.dma_discard_ready() || fabric_.spi_.dma_word_request() ||
      !fabric_.control_.settled_dma_rotation(rotating_)) {
    throw std::runtime_error("Unsupported playback PDAP, SPI or SYSCTL DMA change");
  }
}

void SharcPlaybackDma::select(Clock now) {
  // Within each SPORT pair the odd port precedes the even port. A rotation
  // moves to the next group regardless of the winning channel in this one.
  const auto active = requests_ & (~0U << head_);
  const auto channel = static_cast<unsigned>(std::countr_zero(active != 0 ? active : requests_));
  if (channel == input) {
    const auto request = fabric_.pdap_.dma_request();
    if (!request) { throw std::logic_error("Playback lost queued PDAP request"); }
    access_ = *request;
  } else {
    auto &dma = *ports_[channel];
    const auto request = dma.request();
    if (!request) { throw std::logic_error("Playback lost queued SPORT request"); }
    access_ = *request;
    if (dma.locks_iop_buses()) { chain_end_ = now + SharcSportDma::chain_clocks; }
  }
  selected_ = channel;
  requests_ &= ~(1U << channel);
  if (rotating_) { head_ = ((channel / group_width) + 1) * group_width; }
  due_ = now + SharcDmaTransfer::launch_delay + ((now ^ parity_) & 1U);
}

void SharcPlaybackDma::finish_chain() {
  // Only the descriptor loader observes its elapsed CCLK count. The four
  // reads have already occurred at their own memory deadlines.
  ports_[selected_]->advance_cclk(SharcSportDma::chain_clocks);
  chain_end_ = 0;
  requests_ &= ~(1U << selected_);
  refresh(selected_);
  selected_ = idle;
  due_ = never;
}

void SharcPlaybackDma::grant(Clock now) {
  constexpr unsigned descriptor_spacing = 4;
  auto &bus = fabric_.bus_;
  auto &state = bus.state_;
  if (!state.granted[0]) {
    state.clocks = origin_ + now + 1;
    state.io1_held = chain_end_ != 0;
    state.next_phase = SharcPeripheralPhase::gap;
    state.granted[0] = access_;
  }
  if (selected_ == input) {
    fabric_.service({.group = SharcDmaGroup::idp, .channel = 0, .request = access_});
    requests_ &= ~(1U << input);
    if (fabric_.pdap_.dma_request()) { requests_ |= 1U << input; }
  } else {
    auto &dma = *ports_[selected_];
    dma.service(bus);
    if (chain_end_ != 0) {
      if (const auto next = dma.request()) {
        access_ = *next;
        due_ = now + descriptor_spacing;
      } else {
        due_ = chain_end_;
      }
      return;
    }
    refresh(selected_);
  }
  selected_ = idle;
  due_ = never;
}

void SharcPlaybackDma::advance(Clock now) {
  if (now > due_) { throw std::logic_error("Missed playback DMA deadline"); }
  if (now == due_) {
    if (selected_ == idle) {
      due_ = never;
    } else if (now == chain_end_) {
      finish_chain();
    } else {
      grant(now);
    }
  }
  if (requests_ != 0 && selected_ == idle) { select(now); }
}
}
