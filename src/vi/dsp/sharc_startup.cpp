// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sharc_startup.hpp"

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <ios>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t code_base = 0x8c000;
constexpr auto boot_idle_successor = code_base + 5;
constexpr auto clock_entry = code_base + 0x91;
constexpr auto clock_end = code_base + 0xb2;
constexpr sharc::InterruptRequest boot_interrupt{.source = 12, .vector = code_base + 0x30};
constexpr std::uint32_t pmctl = 0x2000;
constexpr std::uint32_t pll_bypass = 1U << 15;
constexpr unsigned int bytes_per_word = 6;
constexpr unsigned int bits_per_byte = 8;
constexpr std::uint32_t code_storage = 0;
constexpr std::uint32_t io_storage = 1;
constexpr MemoryAccess clock_register{.address = 0, .size = 4};

sharc::CodeSpan code_span(const SharcMemory &memory, std::uint32_t start, std::uint32_t end) {
  sharc::CodeSpan span{.address = start, .parcels = {}};
  for (auto address = start; address < end; ++address) {
    const auto word = memory.read({.address = address, .width = SharcWidth::wide48});
    for (const unsigned int shift : {32U, 16U, 0U}) {
      span.parcels.push_back(static_cast<std::uint16_t>(word >> shift));
    }
  }
  return span;
}

bool pmctl_access(sharc::MemorySpace space, sharc::MemoryView view, std::uint32_t address) {
  return space == sharc::MemorySpace::data && view == sharc::MemoryView::normal_word &&
         address == pmctl;
}

}

void SharcStartup::start(sharc::Core &core, const SharcMemory &memory) {
  for (std::size_t index = 0; index < code_.size() / bytes_per_word; ++index) {
    const auto word = memory.read(
        {.address = code_base + static_cast<std::uint32_t>(index), .width = SharcWidth::wide48});
    for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
      code_[(index * bytes_per_word) + byte] =
          static_cast<std::byte>(word >> (byte * bits_per_byte));
    }
  }
  const sharc::CodeVariant boot{
      .spans = {code_span(memory, boot_idle_successor, boot_idle_successor + 3),
                code_span(memory, boot_interrupt.vector, boot_interrupt.vector + 1),
                code_span(memory, clock_entry, clock_end)},
      .entries = {boot_idle_successor},
      .interrupt_vectors = {boot_interrupt},
      .layout = {
          .regions = {{.space = sharc::MemorySpace::program,
                       .view = sharc::MemoryView::instruction,
                       .first = code_base,
                       .count = code_.size() / bytes_per_word,
                       .storage_id = code_storage,
                       .byte_stride = bytes_per_word,
                       .writable = false,
                       .initialized = true},
                      {.first = pmctl, .count = 1, .storage_id = io_storage, .byte_stride = 4}},
          .ordinary_regions = true}};
  const auto image = sharc::Core::compile({.variants = {boot}, .transitions = {}});
  const sharc::Io io{.owner = this,
                     .read = read,
                     .write = [](void *owner,
                                 sharc::MemorySpace space,
                                 sharc::MemoryView view,
                                 std::uint32_t address,
                                 const std::uint64_t value) noexcept {
                       return pmctl_access(space, view, address) &&
                              static_cast<SharcStartup *>(owner)->write_clock(value);
                     }};
  core.set_memory({.regions = {{.storage_id = code_storage, .bytes = code_}}, .io = io});
  core.reset(boot_idle_successor);
  // The VM supplies the selected boot IRQ enables at the DMA handoff.
  constexpr auto interrupt_enable = 1U << 12;
  auto registers = core.registers();
  registers.mode1 |= interrupt_enable;
  registers.imask |= 1U << boot_interrupt.source;
  core.set_registers(registers);
  static_cast<void>(core.install(image, boot.id));
  core.interrupt(boot_interrupt);
  started_ = true;
}

std::uint64_t
SharcStartup::advance(sharc::Core &core, const SharcMemory &memory, unsigned int transport) try {
  if (!started_) { start(core, memory); }
  const bool bypassed = (clock_.state().control & pll_bypass) != 0;
  clock_access_ = false;
  device_fault_ = {};
  clock_.begin_instruction();
  const auto result = core.run(1);
  if (result.has_fault || result.progress.instructions != 1) {
    std::ostringstream message;
    message << "OS 1.36 SHARC transport " << transport << " at PC 0x" << std::hex
            << core.registers().pc << std::dec << " after " << core.state().progress.instructions
            << " instructions";
    if (!result.fault.detail.empty()) { message << ": " << result.fault.detail; }
    if (device_fault_) {
      try {
        std::rethrow_exception(device_fault_);
      } catch (const std::exception &error) { message << ": " << error.what(); }
    }
    throw std::runtime_error(message.str());
  }
  clock_.commit_instruction();
  if (!clock_access_) {
    const auto clocks = static_cast<std::uint32_t>(result.progress.base_cycles);
    clock_.advance({.core_cycles = clocks, .clkin_cycles = bypassed ? clocks : 0});
  }
  // VM startup clocks use eight ARM cycles per CLKIN cycle and one per
  // nominal SHARC core cycle outside PLL bypass.
  constexpr unsigned int arm_cycles_per_clkin = 8;
  return result.progress.base_cycles * (bypassed ? arm_cycles_per_clkin : 1);
} catch (...) {

  clock_.abort_instruction();
  throw;
}

bool SharcStartup::read(void *owner,
                        sharc::MemorySpace space,
                        sharc::MemoryView view,
                        std::uint32_t address,
                        std::uint64_t &value) noexcept {
  if (!pmctl_access(space, view, address)) { return false; }
  auto &dsp = *static_cast<SharcStartup *>(owner);
  try {
    value = dsp.clock_.read(clock_register);
    dsp.clock_access_ = true;
    return true;
  } catch (...) {
    dsp.device_fault_ = std::current_exception();
    return false;
  }
}

bool SharcStartup::write_clock(std::uint64_t value) noexcept {
  try {
    clock_.write(clock_register, value);
    clock_access_ = true;
    return true;
  } catch (...) {
    device_fault_ = std::current_exception();
    return false;
  }
}

}
