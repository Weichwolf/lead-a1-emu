// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sharc_startup.hpp"

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_view.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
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
constexpr auto loader_entry = code_base + 8;
constexpr auto loader_after_sysctl = code_base + 0x13;
constexpr auto clock_entry = code_base + 0x91;
constexpr auto ram_clear_return = code_base + 0xc3;
constexpr sharc::InterruptRequest boot_interrupt{.source = 12, .vector = code_base + 0x30};
constexpr std::uint32_t pmctl = 0x2000;
constexpr std::uint32_t normal_ram_first = 0x80000;
constexpr std::uint32_t normal_ram_end = 0x100000;
constexpr std::uint32_t pll_bypass = 1U << 15;
constexpr unsigned int bytes_per_word = 6;
constexpr unsigned int bits_per_byte = 8;
constexpr std::uint32_t code_storage = 0;
constexpr std::uint32_t io_storage = 1;
constexpr MemoryAccess clock_register{.address = 0, .size = 4};

struct CodeRange {
  std::uint32_t first;
  std::uint32_t end;
};

constexpr std::array startup_spans{
    CodeRange{.first = boot_idle_successor, .end = loader_entry},
    CodeRange{.first = boot_interrupt.vector, .end = boot_interrupt.vector + 1},
    CodeRange{.first = clock_entry, .end = ram_clear_return + 1},
    CodeRange{.first = loader_entry, .end = loader_after_sysctl}};

sharc::CodeSpan code_span(const SharcMemory &memory, CodeRange range) {
  sharc::CodeSpan span{.address = range.first, .parcels = {}};
  for (auto address = range.first; address < range.end; ++address) {
    const auto word = memory.read({.address = address, .width = SharcWidth::wide48});
    for (const unsigned int shift : {32U, 16U, 0U}) {
      span.parcels.push_back(static_cast<std::uint16_t>(word >> shift));
    }
  }
  return span;
}

sharc::VariantLayout startup_layout(std::size_t word_count) {
  return {.regions = {{.space = sharc::MemorySpace::program,
                       .view = sharc::MemoryView::instruction,
                       .first = code_base,
                       .count = word_count,
                       .storage_id = code_storage,
                       .byte_stride = bytes_per_word,
                       .writable = false,
                       .initialized = true},
                      {.first = pmctl, .count = 1, .storage_id = io_storage, .byte_stride = 4},
                      {.first = sharc_sysctl_word,
                       .count = 1,
                       .storage_id = io_storage,
                       .byte_stride = 4,
                       .writable = false},
                      {.first = normal_ram_first,
                       .count = normal_ram_end - normal_ram_first,
                       .storage_id = io_storage,
                       .byte_stride = 4},
                      {.space = sharc::MemorySpace::program,
                       .first = normal_ram_first,
                       .count = normal_ram_end - normal_ram_first,
                       .storage_id = io_storage,
                       .byte_stride = 4}},
          .ordinary_regions = true};
}

bool pmctl_access(sharc::MemorySpace space, std::uint32_t address) {
  return space == sharc::MemorySpace::data && address == pmctl;
}

bool normal_ram_address(std::uint32_t address) {
  return address >= normal_ram_first && address < normal_ram_end;
}

void check_code_alias(SharcAccess access) {
  const auto target = sharc_memory_view(access);
  if (std::ranges::any_of(startup_spans, [target](CodeRange range) {
        const auto first = sharc_memory_view({.address = range.first, .width = SharcWidth::wide48});
        const auto last =
            sharc_memory_view({.address = range.end - 1, .width = SharcWidth::wide48});
        return target.bank == first.bank && target.cell < last.cell + last.cells &&
               first.cell < target.cell + target.cells;
      })) {
    std::ostringstream message;
    message << "SHARC RAM write to word 0x" << std::hex << access.address
            << " aliases prepared instructions";
    throw std::runtime_error(message.str());
  }
}

}

void SharcStartup::start(sharc::Core &core) {
  for (std::size_t index = 0; index < code_.size() / bytes_per_word; ++index) {
    const auto word = memory_.read(
        {.address = code_base + static_cast<std::uint32_t>(index), .width = SharcWidth::wide48});
    for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
      code_[(index * bytes_per_word) + byte] =
          static_cast<std::byte>(word >> (byte * bits_per_byte));
    }
  }
  const sharc::CodeVariant boot{.spans = {code_span(memory_, startup_spans[0]),
                                          code_span(memory_, startup_spans[1]),
                                          code_span(memory_, startup_spans[2])},
                                .entries = {boot_idle_successor},
                                .interrupt_vectors = {boot_interrupt},
                                .layout = startup_layout(code_.size() / bytes_per_word)};
  const auto image = sharc::Core::compile({.variants = {boot}, .transitions = {}});
  const sharc::Io io{
      .owner = this,
      .read = read,
      .write = [](void *owner,
                  sharc::MemorySpace space,
                  sharc::MemoryView view,
                  auto address,
                  auto value) noexcept {
        return view == sharc::MemoryView::normal_word &&
               static_cast<SharcStartup *>(owner)->write(
                   space, {.address = address, .width = SharcWidth::normal32}, value);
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
  stage_ = Stage::boot;
}

void SharcStartup::enter_loader(sharc::Core &core) {
  const sharc::CodeVariant loader{.spans = {code_span(memory_, startup_spans[3])},
                                  .entries = {loader_entry},
                                  .interrupt_vectors = {},
                                  .layout = startup_layout(code_.size() / bytes_per_word)};
  const auto image = sharc::Core::compile({.variants = {loader}, .transitions = {}});
  static_cast<void>(core.install(image, loader.id));
  stage_ = Stage::loader;
}

std::uint64_t SharcStartup::advance(sharc::Core &core, unsigned int transport) try {
  if (stage_ == Stage::reset) {
    start(core);
  } else if (stage_ == Stage::boot && core.state().registers.pc == loader_entry) {
    enter_loader(core);
  }
  const bool bypassed = (clock_.state().control & pll_bypass) != 0;
  clock_access_ = false;
  device_fault_ = {};
  memory_.set_pc(core.state().registers.pc);
  memory_.begin_instruction();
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
  memory_.commit_instruction();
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

  memory_.abort_instruction();
  clock_.abort_instruction();
  throw;
}

bool SharcStartup::read(void *owner,
                        sharc::MemorySpace space,
                        sharc::MemoryView view,
                        std::uint32_t address,
                        std::uint64_t &value) noexcept {
  if (view != sharc::MemoryView::normal_word) { return false; }
  auto &dsp = *static_cast<SharcStartup *>(owner);
  try {
    if (pmctl_access(space, address)) {
      value = dsp.clock_.read(clock_register);
      dsp.clock_access_ = true;
      return true;
    }
    if (normal_ram_address(address) ||
        (space == sharc::MemorySpace::data && address == sharc_sysctl_word)) {
      value = dsp.memory_.read({.address = address, .width = SharcWidth::normal32});
      return true;
    }
    return false;
  } catch (...) {
    dsp.device_fault_ = std::current_exception();
    return false;
  }
}

bool SharcStartup::write(sharc::MemorySpace space,
                         SharcAccess access,
                         std::uint64_t value) noexcept {
  try {
    if (pmctl_access(space, access.address)) {
      clock_.write(clock_register, value);
      clock_access_ = true;
      return true;
    }
    if (normal_ram_address(access.address)) {
      check_code_alias(access);
      memory_.write(access, value);
      return true;
    }
    return false;
  } catch (...) {
    device_fault_ = std::current_exception();
    return false;
  }
}

}
