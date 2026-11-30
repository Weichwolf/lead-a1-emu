// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_application_io.hpp"

#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/memory.hpp"

#include <algorithm>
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
constexpr SharcIoMapping dpi_enable_registers{.first_word = 0x1c20, .words = 3};
constexpr SharcIoMapping idp_dma_registers{.first_word = 0x2400, .words = 0x30};
constexpr SharcIoMapping picr_registers{.first_word = 0x2200, .words = 4};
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

void SharcApplicationIo::add_layout(sharc::VariantLayout &layout, std::uint32_t storage) const {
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
  accesses_ = std::move(mapped_accesses);
}

std::optional<AccessKind> SharcApplicationIo::issue(std::uint32_t pc) {
  if (const auto pending = iop_.state().request) {
    if (pending->pc != pc) { throw std::logic_error("SHARC PC changed during a held IOP access"); }
    return pending->operation;
  }
  const auto access = std::ranges::find(accesses_, pc, &sharc::AbsoluteDataAccess::pc);
  if (access == accesses_.end()) { return {}; }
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
    if (power_.enabled(SharcClockGate::dai)) {
      dai_data_.advance_half_pclk(1);
      dai_enable_.advance_half_pclk(1);
      dai_pin_.advance_half_pclk(1);
      dai_clock_.advance_half_pclk(1);
      dai_frame_.advance_half_pclk(1);
      pdap_.advance_cclk(1);
    }
    for (auto &sport : sports_) {
      const auto gate = sport.number() < 2 ? SharcClockGate::sport01 : SharcClockGate::sport23;
      if (power_.enabled(gate)) {
        sport.advance_cclk(1);
        sport.advance_half_pclk(1);
      }
    }
    dpi_pin_.advance_half_pclk(1);
    dpi_enable_.advance_half_pclk(1);
    power_.advance_half_pclk(1);
    iop_.tick();
  }
}

}
