// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_application_io.hpp"

#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_dai_interrupt.hpp"
#include "vi/dsp/peripherals/sharc_pcg.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <sharc/core.hpp>
#include <span>
#include <stdexcept>
#include <vector>

namespace lead_a1 {
namespace {

constexpr SharcIoMapping power_register{.first_word = sharc_pmctl1_word, .words = 1};
constexpr SharcIoMapping dai_enable_registers{.first_word = sharc_dai_enable_first_word,
                                              .words = sharc_dai_enable_word_count};
constexpr SharcIoMapping dai_clock_registers{.first_word = 0x2430, .words = 6};
constexpr SharcIoMapping dai_data_registers{.first_word = 0x2440, .words = 7};
constexpr SharcIoMapping dai_frame_registers{.first_word = 0x2450, .words = 5};
constexpr SharcIoMapping dai_pin_registers{.first_word = 0x2460, .words = 5};
constexpr SharcIoMapping dai_interrupt_registers{.first_word = SharcDaiInterrupt::first_word,
                                                 .words = SharcDaiInterrupt::word_count};
constexpr SharcIoMapping dpi_enable_registers{.first_word = 0x1c20, .words = 3};
constexpr SharcIoMapping idp_dma_registers{.first_word = 0x2400, .words = 0x30};
constexpr SharcIoMapping picr_registers{.first_word = 0x2200, .words = 4};
constexpr std::uint32_t sport0a_chain_pointer = 0xc43;
constexpr std::uint32_t sport2a_chain_pointer = 0x443;

bool local_dma_parameter(std::uint32_t address) {
  return address == sport0a_chain_pointer || address == sport2a_chain_pointer ||
         (address >= idp_dma_registers.first_word &&
          address - idp_dma_registers.first_word < idp_dma_registers.words);
}

struct SportFrameRoute {
  unsigned int port;
  unsigned int source;
  unsigned int priority;
};

constexpr std::array sport_frame_routes{SportFrameRoute{.port = 1, .source = 3, .priority = 3},
                                        SportFrameRoute{.port = 0, .source = 6, .priority = 6}};
constexpr unsigned int write_cycles = 5;
constexpr unsigned int read_cycles = 8;

}

SharcApplicationIo::SharcApplicationIo(SharcMemory &memory, SharcSpiPort &spi)
    : memory_(memory),
      spi_(spi),
      pdap_(power_, memory),
      sports_{{{power_, memory, 0}, {power_, memory, 1}, {power_, memory, 2}, {power_, memory, 3}}},
      iop_(memory, peripheral_registers_, window),
      devices_{{{iop_, power_register, power_},
                {iop_, dai_enable_registers, dai_enable_},
                {iop_, dai_clock_registers, dai_clock_},
                {iop_, dai_data_registers, dai_data_},
                {iop_, dai_frame_registers, dai_frame_},
                {iop_, dai_pin_registers, dai_pin_},
                {iop_, dai_interrupt_registers, dai_interrupt_},
                {iop_, dpi_pins, dpi_pin_},
                {iop_, dpi_enable_registers, dpi_enable_},
                {iop_, pdap_registers, pdap_},
                {iop_, pdap_fifo_register, pdap_fifo_},
                {iop_, idp_dma_registers, idp_dma_},
                {iop_, pcg_registers, pcg_},
                {iop_, picr_registers, picr_},
                {iop_, sport01_registers, sport01_},
                {iop_, sport23_registers, sport23_}}} {
  for (auto &sport : sports_) {
    sport.dma(SharcSportChannel::a).bind_status(dma_status_);
    sport.dma(SharcSportChannel::b).bind_status(dma_status_);
  }
  memory.map_io(spi_registers, spi_);
  peripheral_registers_.map_io(spi_registers, spi_);
  for (auto &device : devices_) {
    memory.map_io(device.range, device.port);
    peripheral_registers_.map_io(device.range, device.registers);
  }
}

bool SharcApplicationIo::mapped(std::uint32_t address) const noexcept {
  return std::ranges::any_of(devices_, [address](const auto &device) {
    const auto [first, words] = device.range;
    return address >= first && address - first < words;
  });
}

bool SharcApplicationIo::dai_low_p2_pending() const {
  constexpr unsigned int daili = 12;
  constexpr unsigned int priority = 2;
  return dai_interrupt_.state().low != 0 && (picr_.destinations(daili) & (1U << priority)) != 0;
}

bool SharcApplicationIo::sport_frame_pending(unsigned int transport) const {
  const auto [port, source, priority] = sport_frame_routes.at(transport);
  return serial_dma_ && sports_.at(port).interrupt_request() &&
         (picr_.destinations(source) & (1U << priority)) != 0;
}

bool SharcApplicationIo::instruction_pending() const {
  return iop_.request().has_value();
}

bool SharcApplicationIo::local_dma_read(std::uint32_t pc) const {
  const auto pending = iop_.request();
  if (pending) {
    return local_dma_parameter(pending->address) && read_pending_delivery(pc) &&
           iop_.state().write_count == 0 && routes_settled();
  }
  const auto *access = access_at(pc);
  return access != nullptr && !access->write && local_dma_parameter(access->address) &&
         !iop_.delivery_in() && routes_settled();
}

std::uint32_t SharcApplicationIo::advance_dma_read(std::uint32_t limit) {
  const auto delivery = iop_.delivery_in();
  const auto pending = iop_.request();
  if (!pending || !delivery || *delivery == 0) {
    throw std::logic_error("Missing SHARC DMA read deadline");
  }
  auto &sport = sports_.front();
  const bool held = pending->address == sport0a_chain_pointer && sport.clock_enabled() &&
                    sport.dma(SharcSportChannel::a).locks_iop_buses();
  const auto elapsed =
      held ? limit : static_cast<std::uint32_t>(std::min<std::uint64_t>(limit, *delivery));
  advance_peripheral_span(elapsed);
  iop_.advance_to_boundary(elapsed, held ? std::optional{sport0a_chain_pointer} : std::nullopt);
  return elapsed;
}

bool SharcApplicationIo::waiting_read_at(std::uint32_t pc) const {
  const auto request = iop_.request();
  return request && request->pc == pc && request->operation == AccessKind::read &&
         iop_.quiet_prefix(1) == 1;
}

bool SharcApplicationIo::read_pending_delivery(std::uint32_t pc) const {
  const auto request = iop_.request();
  return request && request->pc == pc && request->operation == AccessKind::read && iop_.waiting();
}

void SharcApplicationIo::acknowledge_sport_frame(unsigned int transport) {
  sports_.at(sport_frame_routes.at(transport).port).acknowledge_interrupt();
}

void SharcApplicationIo::add_layout(sharc::VariantLayout &layout, std::uint32_t storage) const {
  // The ADSP-21489 functional simulator returns zero from these unassigned DM words.
  layout.regions.push_back({.first = 0,
                            .count = low_iop_zero_words,
                            .storage_id = storage,
                            .byte_stride = sizeof(std::uint32_t),
                            .writable = false});
  for (const auto &device : devices_) {
    layout.regions.push_back({.first = device.range.first_word,
                              .count = device.range.words,
                              .storage_id = storage,
                              .byte_stride = sizeof(std::uint32_t)});
  }
}

bool SharcApplicationIo::timed_access(std::uint32_t address) const noexcept {
  const bool spi_word = address >= spi_registers.first_word &&
                        address - spi_registers.first_word < spi_registers.words;
  return spi_word || mapped(address);
}

bool SharcApplicationIo::timed_instruction(std::uint32_t pc) const noexcept {
  return access_at(pc) != nullptr;
}

void SharcApplicationIo::bind_accesses(std::span<const sharc::AbsoluteDataAccess> accesses) {
  std::vector<sharc::AbsoluteDataAccess> mapped_accesses;
  for (const auto access : accesses) {
    if (timed_access(access.address)) { mapped_accesses.push_back(access); }
  }
  // Preserve the first declaration at each PC when image variants overlap.
  std::ranges::stable_sort(mapped_accesses, {}, &sharc::AbsoluteDataAccess::pc);
  bind_timed_accesses(mapped_accesses);
}

void SharcApplicationIo::bind_timed_accesses(std::span<const sharc::AbsoluteDataAccess> accesses) {
  // Preserve the loader's SPI device and post accesses during the application.
  if (!iop_.bound_to(memory_, spi_registers.first_word)) {
    memory_.rebind_io(spi_registers, &spi_, spi_port_);
  }
  accesses_.assign(accesses.begin(), accesses.end());
}

void SharcApplicationIo::bind_source_clock(SharcClockRatio core_to_input) {
  const auto [core, input] = core_to_input;
  if (source_clock_ || input == 0 || 2 * std::uint64_t{input} > core) {
    throw std::logic_error("SHARC PCG source clock requires a settled CCLK/CLKIN ratio");
  }
  // Anchor both source levels at the application handoff. Later code bindings
  // retain the elapsed source phase.
  pcg_.observe(SharcPcgInput::clkin, false);
  pcg_.observe(SharcPcgInput::pclk, false);
  source_clock_.emplace(core_to_input);
}

void SharcApplicationIo::advance_source_clock(bool enabled) {
  if (source_clock_) { source_clock_->advance(pcg_, enabled); }
}

const sharc::AbsoluteDataAccess *SharcApplicationIo::access_at(std::uint32_t pc) const noexcept {
  if (accesses_.empty() || pc < accesses_.front().pc || pc > accesses_.back().pc) {
    return nullptr;
  }
  const auto access = std::ranges::partition_point(
      accesses_, [pc](const sharc::AbsoluteDataAccess &entry) { return entry.pc < pc; });
  return access == accesses_.end() || access->pc != pc ? nullptr : &*access;
}

std::optional<AccessKind> SharcApplicationIo::issue(std::uint32_t pc) {
  if (const auto pending = iop_.request()) {
    if (pending->pc != pc) { throw std::logic_error("SHARC PC changed during a held IOP access"); }
    return pending->operation;
  }
  const auto *access = access_at(pc);
  if (access == nullptr) { return {}; }
  if (access->write && (dac_word_phase_ != DacWordPhase::detached || tdm_words_enabled_)) {
    constexpr std::array serial_routes{dai_pin_registers,
                                       dai_enable_registers,
                                       dai_clock_registers,
                                       dai_frame_registers,
                                       dai_data_registers,
                                       pcg_registers,
                                       power_register};
    const auto writes = [access](SharcIoMapping range) {
      return access->address >= range.first_word &&
             access->address - range.first_word < range.words;
    };
    const bool route_written = std::ranges::any_of(serial_routes, writes);
    dac_word_route_dirty_ |= route_written || writes(sport23_registers);
    tdm_word_route_dirty_ |=
        route_written || writes(sport01_registers) || writes(sport23_registers);
    if (tdm_word_route_dirty_) { word_route_ = WordRoute::unknown; }
  }
  const auto operation = access->write ? AccessKind::write : AccessKind::read;
  iop_.issue({.pc = pc,
              .address = access->address,
              .operation = operation,
              .delivery_cycles = access->write ? write_cycles : read_cycles});
  return operation;
}

SharcApplicationIo::Cycle SharcApplicationIo::before_instruction(std::uint32_t pc) {
  const auto operation = issue(pc);
  if (!operation || !iop_.waiting()) { return Cycle::instruction; }
  advance(1);
  // A read retires on its response clock. A write still takes its own issue clock.
  return *operation == AccessKind::read && iop_.ready() ? Cycle::read_response : Cycle::waiting;
}

std::uint32_t SharcApplicationIo::quiet_application_clocks(std::uint32_t limit) const {
  const auto clocks = static_cast<std::uint32_t>(iop_.quiet_prefix(limit));
  return clocks != 0 && routes_settled() ? clocks : 0;
}

bool SharcApplicationIo::routes_settled() const {
  if (routes_stable_) { return true; }
  if (!serial_dma_ || power_.state().remaining_pclk != 0 || pdap_.state().flush_cclk != 0) {
    return false;
  }
  const auto settled = [](const auto &device) {
    return std::ranges::none_of(device.pending,
                                [](const auto &effect) { return effect.has_value(); });
  };
  return settled(dai_data_.state()) && settled(dai_enable_.state()) && settled(dai_pin_.state()) &&
         settled(dai_clock_.state()) && settled(dai_frame_.state()) && settled(dpi_pin_.state()) &&
         settled(dpi_enable_.state()) && std::ranges::none_of(sports_, &SharcSport::flush_pending);
}

bool SharcApplicationIo::can_age_with_quiet_serial(std::uint32_t clocks) const {
  return clocks != 0 && quiet_application_clocks(clocks) == clocks;
}

bool SharcApplicationIo::advance_quiet_application(std::uint32_t clocks) {
  if (clocks == 0) { return true; }
  if (!routes_stable_ && !can_age_with_quiet_serial(clocks)) { return false; }
  if (!iop_.advance_before_delivery(clocks)) { return false; }
  // Reopening a gate can expose a status transition held while disabled.
  if (!routes_stable_) { dma_status_.remaining = SharcSportDma::StatusDelivery::latency; }
  if (dma_status_.remaining == 0) { return true; }
  for (auto &sport : sports_) {
    if (sport.clock_enabled()) {
      if (!routes_stable_) { sport.advance_cclk(clocks); }
      sport.advance_half_pclk(clocks);
    }
  }
  dma_status_.remaining -= std::min(dma_status_.remaining, clocks);
  routes_stable_ = true;
  return true;
}

bool SharcApplicationIo::can_age_before_serial(std::uint32_t clocks) const {
  if (serial_dma_ || power_.state().remaining_pclk != 0 || iop_.quiet_prefix(clocks) != clocks ||
      pdap_.state().flush_cclk != 0 || std::ranges::any_of(sports_, &SharcSport::flush_pending)) {
    return false;
  }
  const auto settled = [](const auto &device) {
    return std::ranges::none_of(device.pending,
                                [](const auto &effect) { return effect.has_value(); });
  };
  if (!settled(dai_data_.state()) || !settled(dai_enable_.state()) || !settled(dai_pin_.state()) ||
      !settled(dai_clock_.state()) || !settled(dai_frame_.state()) || !settled(dpi_pin_.state()) ||
      !settled(dpi_enable_.state())) {
    return false;
  }
  if (!source_clock_) { return true; }
  return power_.enabled(SharcClockGate::dai) && !serial_clock_running() &&
         source_clock_->quiet_cycles(pcg_) >= clocks;
}

void SharcApplicationIo::advance(std::uint32_t cycles) {
  // Posted writes can reach a device here, even after their instruction retired.
  routes_stable_ = false;
  while (cycles != 0) {
    auto elapsed = cycles;
    if (cycles > 1) {
      if (std::ranges::any_of(sports_, &SharcSport::flush_pending)) { elapsed = 1; }
      if (!serial_dma_ && source_clock_ && elapsed > 1) {
        // Keep the source phase while the next output edge still needs
        // individual publication. The power and IOP deadlines apply below.
        const auto quiet =
            power_.enabled(SharcClockGate::dai) ? source_clock_->quiet_cycles(pcg_) : 0U;
        elapsed = std::min(elapsed, std::max(1U, quiet));
      }
      const auto power = power_.state();
      if (power.remaining_pclk != 0) {
        const auto gate_changes_in = (power.remaining_pclk * 2U) - unsigned{power.half_elapsed};
        elapsed = std::min(elapsed, gate_changes_in);
      }
      const auto delivery = iop_.delivery_in().value_or(elapsed);
      elapsed = static_cast<std::uint32_t>(std::min<std::uint64_t>(elapsed, delivery));
      if (elapsed == 0) { iop_.advance_to_boundary(0); }
    }
    advance_peripheral_span(elapsed, true);
    // The original P6 handler can read CP while DMA is replacing the TCB.
    auto &sport0 = sports_.front();
    const bool loading =
        sport0.clock_enabled() && sport0.dma(SharcSportChannel::a).locks_iop_buses();
    iop_.advance_to_boundary(elapsed,
                             loading ? std::optional{sport0a_chain_pointer} : std::nullopt);
    cycles -= elapsed;
  }
}

void SharcApplicationIo::advance_peripheral_span(std::uint32_t elapsed, bool batch_source_clock) {
  // An IOP delivery applies after elapsed device effects at the same timestamp.
  const bool dai_clock = power_.enabled(SharcClockGate::dai);
  if (dai_clock) {
    dai_data_.advance_half_pclk(elapsed);
    dai_enable_.advance_half_pclk(elapsed);
    dai_pin_.advance_half_pclk(elapsed);
    dai_clock_.advance_half_pclk(elapsed);
    dai_frame_.advance_half_pclk(elapsed);
    pdap_.advance_cclk(elapsed);
  }
  if (!serial_dma_) {
    if (!batch_source_clock || elapsed == 1) {
      advance_source_clock(dai_clock);
    } else if (source_clock_ && (!dai_clock || !source_clock_->advance_quiet(pcg_, elapsed))) {
      throw std::logic_error("SHARC setup clock span crossed a PCG output edge");
    }
  }
  for (auto &sport : sports_) {
    if (sport.clock_enabled()) {
      sport.advance_cclk(elapsed);
      sport.advance_half_pclk(elapsed);
    }
  }
  dpi_pin_.advance_half_pclk(elapsed);
  dpi_enable_.advance_half_pclk(elapsed);
  power_.advance_half_pclk(elapsed);
}

}
