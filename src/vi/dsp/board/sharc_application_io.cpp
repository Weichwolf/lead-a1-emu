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
#include <utility>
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

void SharcApplicationIo::bind_accesses(std::span<const sharc::AbsoluteDataAccess> accesses) {
  std::vector<sharc::AbsoluteDataAccess> mapped_accesses;
  for (const auto access : accesses) {
    const bool spi_word = access.address >= spi_registers.first_word &&
                          access.address - spi_registers.first_word < spi_registers.words;
    if (spi_word || mapped(access.address)) { mapped_accesses.push_back(access); }
  }
  // Preserve the loader's SPI device and post accesses during the application.
  if (!iop_.bound_to(memory_, spi_registers.first_word)) {
    memory_.rebind_io(spi_registers, &spi_, spi_port_);
  }
  // Preserve the first declaration at each PC when image variants overlap.
  std::ranges::stable_sort(mapped_accesses, {}, &sharc::AbsoluteDataAccess::pc);
  accesses_ = std::move(mapped_accesses);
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
  source_clock_ = SourceClock{.ratio = core_to_input};
}

void SharcApplicationIo::advance_source_clock(bool enabled) {
  if (!source_clock_) { return; }
  auto &clock = *source_clock_;
  clock.pclk = !clock.pclk;
  clock.phase += 2 * std::uint64_t{clock.ratio.denominator};
  const bool input_edge = clock.phase >= clock.ratio.numerator;
  if (input_edge) {
    clock.phase -= clock.ratio.numerator;
    clock.clkin = !clock.clkin;
  }
  if (!enabled) { return; }
  pcg_.tick_source(SharcPcgInput::pclk, clock.pclk);
  if (input_edge) { pcg_.tick_source(SharcPcgInput::clkin, clock.clkin); }
}

std::optional<AccessKind> SharcApplicationIo::issue(std::uint32_t pc) {
  if (const auto pending = iop_.request()) {
    if (pending->pc != pc) { throw std::logic_error("SHARC PC changed during a held IOP access"); }
    return pending->operation;
  }
  if (accesses_.empty() || pc < accesses_.front().pc || pc > accesses_.back().pc) { return {}; }
  const auto access = std::ranges::partition_point(
      accesses_, [pc](const sharc::AbsoluteDataAccess &entry) { return entry.pc < pc; });
  if (access == accesses_.end() || access->pc != pc) { return {}; }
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

void SharcApplicationIo::advance(std::uint32_t cycles) {
  for (std::uint32_t cycle = 0; cycle < cycles; ++cycle) {
    // Age effects before each delivery. The new value starts with its full delay.
    const bool dai_clock = power_.enabled(SharcClockGate::dai);
    if (dai_clock) {
      dai_data_.advance_half_pclk(1);
      dai_enable_.advance_half_pclk(1);
      dai_pin_.advance_half_pclk(1);
      dai_clock_.advance_half_pclk(1);
      dai_frame_.advance_half_pclk(1);
      pdap_.advance_cclk(1);
    }
    if (!serial_dma_) { advance_source_clock(dai_clock); }
    for (auto &sport : sports_) {
      if (sport.clock_enabled()) {
        sport.advance_cclk(1);
        sport.advance_half_pclk(1);
      }
    }
    dpi_pin_.advance_half_pclk(1);
    dpi_enable_.advance_half_pclk(1);
    power_.advance_half_pclk(1);
    // The original P6 handler can read CP while DMA is replacing the TCB.
    auto &sport0 = sports_.front();
    const bool loading =
        sport0.clock_enabled() && sport0.dma(SharcSportChannel::a).locks_iop_buses();
    iop_.tick(loading ? std::optional{sport0a_chain_pointer} : std::nullopt);
  }
}

}
