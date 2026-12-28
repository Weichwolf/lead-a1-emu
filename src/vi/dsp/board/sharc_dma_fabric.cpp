// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_dma_fabric.hpp"

#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_dai_interrupt.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/peripherals/sharc_sport_dma.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>

namespace lead_a1 {
namespace {
constexpr std::array sport_groups{
    SharcDmaGroup::sport01, SharcDmaGroup::sport23, SharcDmaGroup::sport45, SharcDmaGroup::sport67};
constexpr std::array sport_channels{SharcSportChannel::a, SharcSportChannel::b};
constexpr auto io0 = SharcMemoryMaster::io0;
constexpr unsigned int chain_read_wait = 3; // Four CCLK per back-to-back IOD0 read (HWR3-49).

}

SharcDmaFabric::SharcDmaFabric(SharcControl &control,
                               SharcMemory &memory,
                               SharcSpi &spi,
                               SharcPdap &pdap,
                               std::span<SharcSport *const> sports,
                               SharcDmaFabricState initial,
                               SharcDaiInterrupt *dai_interrupt)
    : control_(control),
      memory_(memory),
      spi_(spi),
      pdap_(pdap),
      dai_interrupt_(dai_interrupt),
      bus_(memory, initial.memory_bus),
      arbiter_(control, memory, initial.arbiter),
      chain_(initial.chain) {
  if (sports.empty() || sports.size() > sports_.size() || sports.size() % 2 != 0) {
    throw std::invalid_argument("DMA fabric requires complete SPORT pairs starting at SPORT0");
  }
  for (unsigned int index = 0; index < sports.size(); ++index) {
    if (sports[index] == nullptr || sports[index]->number() != index) {
      throw std::invalid_argument("DMA fabric requires distinct ordered SPORT owners");
    }
  }
  std::ranges::copy(sports, sports_.begin());
  const auto transfer = initial.arbiter.transfer;
  const auto pending = initial.memory_bus.pending[0];
  const auto grant = initial.memory_bus.granted[0];
  if (transfer) {
    const auto &candidate = transfer->candidate;
    const bool spi_or_idp =
        candidate.group == SharcDmaGroup::spi || candidate.group == SharcDmaGroup::idp;
    const bool bound = (spi_or_idp && candidate.channel == 0) || sport_dma(candidate) != nullptr;
    if (!bound) { throw std::invalid_argument("DMA fabric snapshot has an unbound producer"); }
  }
  if (chain_) {
    validate_chain(initial, *chain_);
  } else if (!transfer || !transfer->submitted) {
    if (pending || grant) {
      throw std::invalid_argument("DMA fabric snapshot has an unowned IOD0 request");
    }
  } else if (pending != transfer->candidate.request && grant != transfer->candidate.request) {
    throw std::invalid_argument("DMA fabric snapshot has no matching submitted request");
  }
}

void SharcDmaFabric::validate_chain(const SharcDmaFabricState &initial,
                                    const SharcDmaChainState &chain) const {
  const auto *dma = sport_dma(chain.first);
  const auto &bus = initial.memory_bus;
  const auto transfer = initial.arbiter.transfer;
  if (dma == nullptr || chain.read_wait > chain_read_wait) {
    throw std::invalid_argument("DMA fabric snapshot has an invalid chain owner");
  }
  const auto load = dma->snapshot().load;
  if (!load || chain.first.request.access.address != load->index_address ||
      chain.first.request.access.width != SharcWidth::normal32 ||
      chain.first.request.kind != AccessKind::read || chain.first.request.value != 0 ||
      (load->received == 0 && (!transfer || transfer->candidate != chain.first)) ||
      (load->received != 0 && transfer)) {
    throw std::invalid_argument("DMA fabric snapshot has no matching chain load");
  }
  const bool before_lock = load->elapsed_cclk == 0 && load->received == 0 && transfer &&
                           transfer->remaining_half_pclk == SharcDmaTransfer::launch_delay;
  if ((bus.carried[1] || bus.granted[1]) && !before_lock) {
    throw std::invalid_argument("DMA fabric snapshot overlaps an active chain with IOD1");
  }
  const auto pending = bus.pending[0];
  const auto grant = bus.granted[0];
  const auto request = dma->request();
  if ((pending && pending != request) || (grant && grant != request) ||
      ((pending || grant || load->received == 0) && chain.read_wait != 0) ||
      (transfer && transfer->submitted != (pending || grant))) {
    throw std::invalid_argument("DMA fabric snapshot has no matching chain request");
  }
}

void SharcDmaFabric::idle() const {
  if (memory_.active()) {
    throw std::logic_error("DMA fabric during an active memory transaction");
  }
}

SharcDmaFabricState SharcDmaFabric::snapshot() const {
  idle();
  return {.memory_bus = bus_.state(), .arbiter = arbiter_.snapshot(), .chain = chain_};
}

std::size_t SharcDmaFabric::candidates(std::span<SharcDmaCandidate> output) const {
  std::size_t count{};
  const auto append = [&output, &count](SharcDmaCandidate candidate) {
    output[count] = candidate;
    return ++count == output.size();
  };
  if (const auto request = spi_.dma_word_request();
      request && append({.group = SharcDmaGroup::spi, .request = *request})) {
    return count;
  }
  if (const auto request = pdap_.dma_request();
      request && append({.group = SharcDmaGroup::idp, .request = *request})) {
    return count;
  }
  for (unsigned int port = 0; port < sports_.size(); ++port) {
    if (sports_[port] == nullptr) { break; }
    if (!sports_[port]->dma_pending()) { continue; }
    for (unsigned int lane = 0; lane < sport_channels.size(); ++lane) {
      const auto request = sports_[port]->dma(sport_channels[lane]).request();
      if (request && append({.group = sport_groups[port / 2],
                             .channel = (port % 2 == 0 ? 2U : 0U) + lane,
                             .request = *request})) {
        return count;
      }
    }
  }
  return count;
}

SharcSportDma *SharcDmaFabric::sport_dma(const SharcDmaCandidate &candidate) const {
  if (candidate.channel >= 4) { return nullptr; }
  for (unsigned int pair = 0; pair < sport_groups.size(); ++pair) {
    if (candidate.group != sport_groups[pair]) { continue; }
    const auto port = (pair * 2) + (candidate.channel < 2 ? 1U : 0U);
    auto *sport = sports_[port];
    return sport == nullptr ? nullptr : &sport->dma(sport_channels[candidate.channel % 2]);
  }
  return nullptr;
}

void SharcDmaFabric::select() {
  if (chain_ || arbiter_.current_.transfer) { return; }
  if (pdap_.dma_discard_ready()) { pdap_.discard_dma_word(); }
  std::array<SharcDmaCandidate, candidate_capacity> pending{};
  const auto count = candidates(pending);
  const auto selected = arbiter_.select(std::span(pending).first(count));
  if (!selected) { return; }
  const auto *dma = sport_dma(*selected);
  if (dma != nullptr && dma->locks_iop_buses()) { chain_ = SharcDmaChainState{.first = *selected}; }
}

void SharcDmaFabric::submit() {
  arbiter_.advance_half_pclk(1);
  const auto transfer = arbiter_.snapshot().transfer;
  if (transfer) {
    if (!transfer->submitted && transfer->remaining_half_pclk == 0) { arbiter_.launch(bus_); }
  } else if (chain_ && chain_->read_wait == 0 && !bus_.state().pending[0]) {
    const auto request = sport_dma(chain_->first)->request();
    if (request) { bus_.request(io0, *request); }
  }
}

void SharcDmaFabric::service(const SharcDmaCandidate &candidate) {
  const auto grant = bus_.grant(io0);
  if (!grant || grant != candidate.request) {
    throw std::runtime_error("DMA fabric service requires its exact selected IOD0 grant");
  }
  if (candidate.group == SharcDmaGroup::spi && candidate.channel == 0) {
    spi_.service_dma_word(bus_);
    return;
  }
  if (candidate.group == SharcDmaGroup::idp && candidate.channel == 0) {
    if (pdap_.service_dma(bus_) && dai_interrupt_ != nullptr) {
      dai_interrupt_->complete_idp_dma(1);
      pdap_.acknowledge_dma(1);
    }
    return;
  }
  auto *dma = sport_dma(candidate);
  if (dma != nullptr) {
    dma->service(bus_);
    return;
  }
  throw std::runtime_error("DMA fabric producer group is not bound");
}

void SharcDmaFabric::service_chain(SharcDmaChainState &chain, SharcSportDma &dma) {
  dma.service(bus_);
  if (arbiter_.snapshot().transfer) { arbiter_.retire(bus_); }
  if (!dma.locks_iop_buses()) {
    chain_.reset();
  } else if (dma.request()) {
    chain.read_wait = chain_read_wait;
  }
}

std::optional<SharcDmaFabric::LocalGrant> SharcDmaFabric::local_grant() const {
  idle();
  const auto &bus = bus_.state();
  const auto &transfer = arbiter_.current_.transfer;
  if (bus.pending[1] || bus.carried[1] || bus.pending[2] || bus.pending[3] ||
      std::ranges::any_of(bus.granted, [](const auto &grant) { return grant.has_value(); })) {
    return {};
  }
  if (!transfer) {
    if (chain_) {
      // The descriptor owns both buses. After its initial selection an
      // outstanding read takes precedence over the next descriptor word.
      if (bus.pending[0]) { return LocalGrant{.word = bus.pending[0]}; }
      const auto *dma = sport_dma(chain_->first);
      if (dma == nullptr || !dma->locks_iop_buses()) { return {}; }
      return LocalGrant{.word = dma->request()};
    }
    if (bus.pending[0]) { return {}; }
    return LocalGrant{};
  }
  const auto &selected = transfer->candidate;
  if (selected.group != SharcDmaGroup::sport01 && selected.group != SharcDmaGroup::sport23 &&
      selected.group != SharcDmaGroup::idp) {
    return {};
  }
  return LocalGrant{.word = selected.request};
}

// Selection and snapshot restore validate the captured normal32 request.
// If its launch falls on an available active phase, submission and grant
// coincide. Publish the grant before service so an error retains the same
// retry state, including elapsed bus time, as the contended path.
bool SharcDmaFabric::grant_selected() {
  auto &selected = arbiter_.current_.transfer;
  auto &bus = bus_.state_;
  if (chain_ || !selected || selected->submitted || selected->remaining_half_pclk > 1 ||
      bus.next_phase != SharcPeripheralPhase::active || bus.pending[0] || bus.pending[1] ||
      bus.pending[2] || bus.pending[3] || bus.clocks == std::numeric_limits<std::uint64_t>::max()) {
    return false;
  }
  selected->remaining_half_pclk = 0;
  selected->submitted = true;
  bus.granted[0] = selected->candidate.request;
  bus.io1_held = false;
  ++bus.clocks;
  bus.next_phase = SharcPeripheralPhase::gap;
  return true;
}

void SharcDmaFabric::deliver_event() {
  idle();
  for (const auto &grant : bus_.state().granted) {
    if (grant) { throw std::runtime_error("DMA fabric retry/consume grants before next clock"); }
  }
  control_.advance_half_pclk(1);
  if (chain_ && bus_.state().carried[1]) {
    // This transfer was already launched before the chain won. Give it the
    // carry clock before the chain takes both buses.
    bus_.advance();
    return;
  }
  if (!grant_selected()) {
    submit();
    bus_.advance(chain_.has_value());
  }
  if (chain_) {
    auto *dma = sport_dma(chain_->first);
    dma->advance_cclk(1);
    if (chain_->read_wait != 0) { --chain_->read_wait; }
    if (bus_.grant(io0)) {
      service_chain(*chain_, *dma);
    } else if (!dma->locks_iop_buses()) {
      chain_.reset();
    }
  } else if (bus_.grant(io0)) {
    const auto transfer = arbiter_.snapshot().transfer;
    if (!transfer) { throw std::logic_error("Unowned fabric IOD0 grant"); }
    service(transfer->candidate);
    arbiter_.retire(bus_);
  }
  select();
}

bool SharcDmaFabric::can_advance_idle(std::uint64_t clocks) const {
  return clocks == 0 || quiet_prefix(clocks) == clocks;
}

bool SharcDmaFabric::advance_idle(std::uint64_t clocks) {
  if (clocks == 0) { return true; }
  const auto admission = idle_span(clocks);
  if (admission.clocks != clocks) { return false; }
  bus_.advance_admitted_idle(clocks, chain_.has_value());
  arbiter_.advance_half_pclk(clocks);
  // A queued request becomes observable only at its SRAM grant. Retain the
  // request if the owner stops between submission and that grant.
  const auto &transfer = arbiter_.current_.transfer;
  if (transfer && !transfer->submitted && transfer->remaining_half_pclk == 0) {
    arbiter_.launch(bus_);
  }
  if (chain_) {
    // Descriptor reads or final publication bound every admitted chain interval.
    const auto age = static_cast<std::uint32_t>(clocks);
    sport_dma(chain_->first)->advance_cclk(age);
    chain_->read_wait -= std::min(chain_->read_wait, age);
  }
  if (admission.select_after) { select(); }
  return true;
}

std::uint64_t SharcDmaFabric::quiet_prefix(std::uint64_t limit) const {
  return idle_span(limit).clocks;
}

SharcDmaFabric::IdleSpan SharcDmaFabric::idle_span(std::uint64_t limit) const try {
  limit = bus_.quiet_prefix(limit, chain_.has_value());
  if (limit == 0) { return {}; }
  const auto control = control_.snapshot();
  if (std::ranges::any_of(control.dma_commands,
                          [](const auto &command) { return command.has_value(); })) {
    return {};
  }
  const auto &arbitration = arbiter_.current_;
  if (arbitration.transfer && !arbitration.transfer->submitted) {
    const auto until_launch = std::max(1U, arbitration.transfer->remaining_half_pclk);
    const auto gap = bus_.state().next_phase == SharcPeripheralPhase::gap;
    const bool queued = !chain_ && !bus_.state().pending[0] && (gap == (until_launch % 2 != 0));
    limit = std::min<std::uint64_t>(limit, queued ? until_launch : until_launch - 1);
  }
  if (chain_) {
    const auto &dma = *sport_dma(chain_->first);
    const auto pending = dma.request();
    if (pending && !arbitration.transfer && !bus_.state().pending[0]) {
      limit = std::min<std::uint64_t>(limit, chain_->read_wait);
    }
    if (const auto completion = dma.chain_completion_in()) {
      limit = std::min<std::uint64_t>(limit, *completion - 1);
    }
    return {.clocks = limit};
  }
  if (arbitration.transfer) { return {.clocks = limit}; }
  if (arbitration.mode != control.dma_rotation || pdap_.dma_discard_ready()) { return {}; }
  std::array<SharcDmaCandidate, 1> first{};
  if (candidates(first) == 0) { return {.clocks = limit}; }
  if (first.front().group != SharcDmaGroup::idp) { return {}; }
  // Check for a second producer only when an IDP request could stay local.
  std::array<SharcDmaCandidate, 2> waiting{};
  if (candidates(waiting) != 1) { return {}; }
  // Selection follows the bus clock and leaves the word unsubmitted until
  // the normal arbiter launch delay. Both clocks remain on this owner.
  return {.clocks = 1, .select_after = true};
} catch (const std::logic_error &) {

  // Event delivery owns fault ordering and diagnostics for an unavailable preview.
  return {};
} catch (const std::runtime_error &) { return {}; }

void SharcDmaFabric::retry() {
  idle();
  if (chain_ && bus_.grant(io0)) {
    service_chain(*chain_, *sport_dma(chain_->first));
    return;
  }
  const auto transfer = arbiter_.snapshot().transfer;
  if (!transfer || !transfer->submitted || !bus_.grant(io0)) {
    throw std::runtime_error("DMA fabric has no retained grant to retry");
  }
  service(transfer->candidate);
  arbiter_.retire(bus_);
}
}
