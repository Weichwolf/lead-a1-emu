// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sharc_startup.hpp"

#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_view.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_dai_enable.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi_port.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <ios>
#include <optional>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <span>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t code_base = 0x8c000;
constexpr auto foreground_entry = code_base + 3;
constexpr auto foreground_end = foreground_entry + 2;
constexpr auto boot_idle_successor = code_base + 5;
constexpr auto loader_entry = code_base + 8;
constexpr auto stream_entry = code_base + 0x15;
constexpr auto finalizer_entry = code_base + 0x7c;
constexpr auto clock_entry = code_base + 0x91;
constexpr auto ram_clear_return = code_base + 0xc3;
constexpr sharc::InterruptRequest spi_interrupt{.source = SharcStartup::spi_interrupt_source,
                                                .vector = code_base + 0x30};
constexpr std::uint32_t pmctl = 0x2000;
constexpr std::uint32_t normal_ram_first = 0x80000;
constexpr std::uint32_t normal_ram_end = 0x100000;
constexpr std::uint32_t ram_bank_size = 0x20000;
constexpr std::uint32_t short_ram_end = 0x200000;
constexpr std::uint32_t pll_bypass = 1U << 15;
constexpr std::uint32_t boot_mode1 = 1U << 12;
constexpr unsigned int bytes_per_word = 6;
constexpr unsigned int bits_per_byte = 8;
constexpr std::uint32_t code_storage = 0;
constexpr std::uint32_t io_storage = 1;
constexpr std::uint32_t visa_storage = 2;
constexpr MemoryAccess clock_register{.address = 0, .size = 4};
constexpr std::uint32_t visa_second_call = 0x1c47d4;
constexpr std::uint32_t visa_application_call_end = 0x1c47d7;
constexpr std::array<std::uint32_t, 2> visa_application_entry{0x1c5b8d, 0x1c5b15};
constexpr std::uint32_t application_enable_end = 141;
constexpr unsigned int iop_write_cycles = 5;
constexpr unsigned int iop_read_cycles = 8;
// The startup profile uses eight ARM cycles per CLKIN cycle during PLL bypass.
constexpr unsigned int arm_cycles_per_clkin = 8;

struct CodeRange {
  std::uint32_t first;
  std::uint32_t end;
};

constexpr CodeRange visa_jump{.first = foreground_end, .end = foreground_end + 1};
constexpr std::array boot_spans{
    CodeRange{.first = boot_idle_successor, .end = loader_entry},
    CodeRange{.first = spi_interrupt.vector, .end = spi_interrupt.vector + 1},
    CodeRange{.first = clock_entry, .end = ram_clear_return + 1}};
constexpr std::array setup_spans{CodeRange{.first = loader_entry, .end = stream_entry}};
constexpr std::array stream_spans{CodeRange{.first = stream_entry, .end = code_base + 0x30},
                                  CodeRange{.first = code_base + 0x31, .end = code_base + 0x3d},
                                  CodeRange{.first = code_base + 0x48, .end = code_base + 0x60},
                                  CodeRange{.first = code_base + 0x7b, .end = code_base + 0x7c}};
constexpr std::array finalizer_spans{boot_spans[1],
                                     CodeRange{.first = finalizer_entry, .end = clock_entry}};
constexpr std::array visa_spans{CodeRange{.first = 0x1c47d1, .end = visa_second_call},
                                CodeRange{.first = 0x1c0528, .end = 0x1c058c}};

auto visa_application_spans(std::uint32_t entry) {
  return std::array{CodeRange{.first = visa_second_call, .end = visa_application_call_end},
                    CodeRange{.first = entry, .end = entry + application_enable_end}};
}

sharc::CodeSpan code_span(const SharcMemory &memory, CodeRange range) {
  sharc::CodeSpan span{.address = range.first, .parcels = {}};
  for (auto address = range.first; address < range.end; ++address) {
    const auto word =
        memory.read({.address = address, .width = SharcWidth::wide48}, AccessKind::fetch);
    for (const unsigned int shift : {32U, 16U, 0U}) {
      span.parcels.push_back(static_cast<std::uint16_t>(word >> shift));
    }
  }
  return span;
}

sharc::VariantLayout startup_layout(std::size_t word_count, bool finalizer = false) {
  sharc::VariantLayout layout{
      .regions = {{.space = sharc::MemorySpace::program,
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
                   .writable = finalizer},
                  {.first = sharc_spi_first_word,
                   .count = sharc_spi_word_count,
                   .storage_id = io_storage,
                   .byte_stride = 4},
                  {.view = sharc::MemoryView::short_word,
                   .first = normal_ram_end,
                   .count = short_ram_end - normal_ram_end,
                   .storage_id = io_storage,
                   .byte_stride = 2},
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
  if (finalizer) {
    // The combined PX move reads three columns of live RAM after header DMA.
    layout.regions.push_back({.space = sharc::MemorySpace::program,
                              .view = sharc::MemoryView::packed_48,
                              .first = normal_ram_first,
                              .count = normal_ram_end - normal_ram_first,
                              .storage_id = io_storage,
                              .byte_stride = bytes_per_word,
                              .writable = false});
  }
  return layout;
}

sharc::VariantLayout foreground_layout(std::size_t word_count, const SharcControl &control) {
  auto layout = startup_layout(word_count, true);
  std::erase_if(layout.regions, [](const auto &region) {
    return region.first == normal_ram_first && region.view == sharc::MemoryView::normal_word;
  });
  for (auto &region : layout.regions) {
    if (region.view == sharc::MemoryView::packed_48) { region.writable = true; }
  }
  for (auto bank = normal_ram_first; bank < normal_ram_end; bank += ram_bank_size) {
    const bool extended = control.data_width(bank) == SharcWidth::extended40;
    for (const auto space : {sharc::MemorySpace::data, sharc::MemorySpace::program}) {
      layout.regions.push_back(
          {.space = space,
           .view = extended ? sharc::MemoryView::extended : sharc::MemoryView::normal_word,
           .first = bank,
           .count = ram_bank_size,
           .storage_id = io_storage,
           .byte_stride = extended ? 5U : 4U});
    }
  }
  return layout;
}

bool pmctl_access(sharc::MemorySpace space, std::uint32_t address) {
  return space == sharc::MemorySpace::data && address == pmctl;
}

bool normal_ram_address(std::uint32_t address) {
  return address >= normal_ram_first && address < normal_ram_end;
}

std::optional<SharcAccess>
startup_access(sharc::MemorySpace space, sharc::MemoryView view, std::uint32_t address) {
  if (view == sharc::MemoryView::packed_48 && space == sharc::MemorySpace::program &&
      normal_ram_address(address)) {
    return SharcAccess{.address = address, .width = SharcWidth::wide48};
  }
  if (view == sharc::MemoryView::extended && normal_ram_address(address)) {
    return SharcAccess{.address = address, .width = SharcWidth::extended40};
  }
  if (view == sharc::MemoryView::short_word && space == sharc::MemorySpace::data &&
      address >= normal_ram_end && address < short_ram_end) {
    return SharcAccess{.address = address, .width = SharcWidth::short16};
  }
  const bool spi_port =
      address >= sharc_spi_first_word && address - sharc_spi_first_word < sharc_spi_word_count;
  const bool dai_enable = address >= sharc_dai_enable_first_word &&
                          address - sharc_dai_enable_first_word < sharc_dai_enable_word_count;
  const bool io =
      space == sharc::MemorySpace::data && (address == pmctl || address == sharc_pmctl1_word ||
                                            address == sharc_sysctl_word || spi_port || dai_enable);
  if (view == sharc::MemoryView::normal_word && (io || normal_ram_address(address))) {
    return SharcAccess{.address = address, .width = SharcWidth::normal32};
  }
  return {};
}

void check_code_alias(SharcAccess access, bool visa, std::uint32_t application_entry) {
  const auto target = sharc_memory_view(access);
  const auto overlaps = [target](CodeRange range, SharcWidth width) {
    const auto first = sharc_memory_view({.address = range.first, .width = width});
    const auto last = sharc_memory_view({.address = range.end - 1, .width = width});
    return target.bank == first.bank && target.cell < last.cell + last.cells &&
           first.cell < target.cell + target.cells;
  };
  const auto native = [&overlaps](CodeRange range) { return overlaps(range, SharcWidth::wide48); };
  const auto short_word = [&overlaps](CodeRange range) {
    return overlaps(range, SharcWidth::short16);
  };
  const bool aliased = [&] {
    if (application_entry != 0) {
      return std::ranges::any_of(visa_application_spans(application_entry), short_word);
    }
    if (visa) { return native(visa_jump) || std::ranges::any_of(visa_spans, short_word); }
    return std::ranges::any_of(boot_spans, native) || std::ranges::any_of(setup_spans, native) ||
           std::ranges::any_of(stream_spans, native) ||
           std::ranges::any_of(finalizer_spans, native);
  }();
  if (aliased) {
    std::ostringstream message;
    message << "SHARC RAM write to word 0x" << std::hex << access.address
            << " aliases prepared instructions";
    throw std::runtime_error(message.str());
  }
}

}

std::uint64_t SharcStartup::bound_word(std::uint32_t address) const {
  std::uint64_t result{};
  const auto offset = (address - code_base) * bytes_per_word;
  for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
    result |= static_cast<std::uint64_t>(code_.at(offset + byte)) << (byte * bits_per_byte);
  }
  return result;
}

void SharcStartup::bind_word(InstructionWord word) {
  const auto offset = (word.address - code_base) * bytes_per_word;
  for (unsigned int byte = 0; byte < bytes_per_word; ++byte) {
    code_.at(offset + byte) = static_cast<std::byte>(word.value >> (byte * bits_per_byte));
  }
}

void SharcStartup::bind_memory(sharc::Core &core) {
  const sharc::Io io{.owner = this,
                     .read = read,
                     .write = [](void *owner,
                                 sharc::MemorySpace space,
                                 sharc::MemoryView view,
                                 auto address,
                                 auto value) noexcept {
                       const auto access = startup_access(space, view, address);
                       return access &&
                              static_cast<SharcStartup *>(owner)->write(space, *access, value);
                     }};
  core.set_memory({.regions = {{.storage_id = code_storage, .bytes = code_},
                               {.storage_id = visa_storage, .bytes = visa_code_}},
                   .io = io});
}

void SharcStartup::start(sharc::Core &core) {
  for (auto address = code_base; address < code_base + code_.size() / bytes_per_word; ++address) {
    bind_word({.address = address,
               .value = memory_.read({.address = address, .width = SharcWidth::wide48})});
  }
  const sharc::CodeVariant boot{.spans = {code_span(memory_, boot_spans[0]),
                                          code_span(memory_, boot_spans[1]),
                                          code_span(memory_, boot_spans[2])},
                                .entries = {boot_idle_successor},
                                .interrupt_vectors = {spi_interrupt},
                                .layout = startup_layout(code_.size() / bytes_per_word)};
  const auto image = sharc::Core::compile({.variants = {boot}, .transitions = {}},
                                          {.callbacks = {}, .mode1_context = boot_mode1});
  bind_memory(core);
  core.reset(boot_idle_successor);
  // The VM supplies the selected boot IRQ enables at the DMA handoff.
  auto registers = core.registers();
  registers.mode1 = boot_mode1;
  registers.imask |= 1U << spi_interrupt.source;
  core.set_registers(registers);
  static_cast<void>(core.install(image, boot.id));
  core.latch_interrupt(spi_interrupt.source);
  core.interrupt(spi_interrupt);
  stage_ = Stage::boot;
}

void SharcStartup::enter_loader(sharc::Core &core) {
  const auto entry = core.state().registers.pc;
  auto next = Stage::loader;
  std::span<const CodeRange> ranges = stream_spans;
  if (entry == loader_entry) {
    next = Stage::loader_setup;
    ranges = setup_spans;
  }
  if (entry == finalizer_entry) {
    next = Stage::finalizer;
    ranges = finalizer_spans;
  }
  sharc::CodeVariant loader{
      .spans = {},
      .entries = {entry},
      .interrupt_vectors = {},
      .layout = startup_layout(code_.size() / bytes_per_word, next == Stage::finalizer)};
  for (const auto range : ranges) { loader.spans.push_back(code_span(memory_, range)); }
  if (next == Stage::finalizer) { loader.interrupt_vectors.push_back(spi_interrupt); }
  const auto image =
      sharc::Core::compile({.variants = {loader}, .transitions = {}},
                           {.callbacks = {}, .mode1_context = core.state().registers.mode1});
  static_cast<void>(core.install(image, loader.id));
  stage_ = next;
}

std::uint64_t SharcStartup::enter_spi_interrupt(sharc::Core &core, unsigned int transport) {
  memory_.set_pc(core.state().registers.pc);
  const auto word = memory_.read({.address = spi_interrupt.vector, .width = SharcWidth::wide48});
  if (bound_word(spi_interrupt.vector) != word) {
    std::ostringstream message;
    message << "OS 1.36 SHARC transport " << transport << " SPI vector fetch at 0x" << std::hex
            << spi_interrupt.vector << " from PC 0x" << core.state().registers.pc
            << " differs from the installed image";
    throw std::runtime_error(message.str());
  }
  const auto previous = core.state().progress.base_cycles;
  core.interrupt(spi_interrupt);
  const auto clocks = static_cast<std::uint32_t>(core.state().progress.base_cycles - previous);
  clock_.advance({.core_cycles = clocks});
  control_.advance_internal_clocks(clocks);
  stage_ = Stage::finalizer_irq;
  return clocks;
}

void SharcStartup::prepare_foreground(sharc::Core &core) {
  const auto &registers = core.state().registers;
  memory_.set_pc(registers.pc);
  constexpr auto last = foreground_end - 1;
  const auto start =
      memory_.read({.address = foreground_entry, .width = SharcWidth::wide48}, AccessKind::fetch);
  const auto end = memory_.read({.address = last, .width = SharcWidth::wide48}, AccessKind::fetch);
  if (foreground_loop_ && start == bound_word(foreground_entry) && end == bound_word(last)) {
    return;
  }
  if (!foreground_loop_) {
    if (registers.loop_address_depth == 0) {
      throw std::runtime_error("SHARC foreground entry has no live arithmetic DO");
    }
    constexpr unsigned condition_shift = 24;
    const auto loop = registers.loop_address_stack.at(registers.loop_address_depth - 1);
    foreground_loop_ = {.start = foreground_entry,
                        .condition = static_cast<std::uint8_t>(loop >> condition_shift),
                        .program_store_before_fetch = true};
  }
  const sharc::CodeVariant variant{
      .spans = {code_span(memory_, {.first = foreground_entry, .end = foreground_end})},
      .entries = {foreground_entry},
      .interrupt_vectors = {},
      .layout = foreground_layout(code_.size() / bytes_per_word, control_),
      .deferred_loop = foreground_loop_};
  const auto image = sharc::Core::compile({.variants = {variant}, .transitions = {}},
                                          {.callbacks = {}, .mode1_context = registers.mode1});
  bind_word({.address = foreground_entry, .value = start});
  bind_word({.address = last, .value = end});
  static_cast<void>(core.install(image, variant.id));
  stage_ = Stage::foreground;
}

void SharcStartup::prepare_visa(sharc::Core &core, unsigned int transport) {
  const bool application = stage_ == Stage::visa;
  const auto application_entry = application ? visa_application_entry.at(transport) : 0;
  const auto pc = core.state().registers.pc;
  memory_.set_pc(pc);
  sharc::CodeVariant variant{.spans = {},
                             .entries = {pc},
                             .interrupt_vectors = {},
                             .layout = foreground_layout(code_.size() / bytes_per_word, control_)};
  if (application) {
    variant.layout.regions.push_back(
        {.first = sharc_pmctl1_word, .count = 1, .storage_id = io_storage, .byte_stride = 4});
    variant.layout.regions.push_back({.first = sharc_dai_enable_first_word,
                                      .count = sharc_dai_enable_word_count,
                                      .storage_id = io_storage,
                                      .byte_stride = 4});
  } else {
    variant.spans.push_back(code_span(memory_, visa_jump));
  }
  std::vector<std::byte> parcels;
  const auto ranges = application ? visa_application_spans(application_entry) : visa_spans;
  for (const auto range : ranges) {
    auto &span = variant.spans.emplace_back(
        range.first, sharc::InstructionSet::visa, std::vector<std::uint16_t>{});
    variant.layout.regions.push_back({.space = sharc::MemorySpace::program,
                                      .view = sharc::MemoryView::short_instruction,
                                      .first = range.first,
                                      .count = range.end - range.first,
                                      .storage_id = visa_storage,
                                      .byte_offset = parcels.size(),
                                      .byte_stride = sizeof(std::uint16_t),
                                      .writable = false,
                                      .initialized = true});
    for (auto address = range.first; address < range.end; ++address) {
      const auto parcel =
          memory_.read({.address = address, .width = SharcWidth::short16}, AccessKind::fetch);
      span.parcels.push_back(static_cast<std::uint16_t>(parcel));
      parcels.push_back(static_cast<std::byte>(parcel));
      parcels.push_back(static_cast<std::byte>(parcel >> bits_per_byte));
    }
  }
  const auto image =
      sharc::Core::compile({.variants = {variant}, .transitions = {}},
                           {.callbacks = {}, .mode1_context = core.state().registers.mode1});
  std::vector<sharc::AbsoluteDataAccess> application_accesses;
  if (application) {
    for (const auto access : image.absolute_data_accesses()) {
      if (iop_.bound_to(memory_, access.address)) { application_accesses.push_back(access); }
    }
  } else {
    bind_word(
        {.address = pc,
         .value = memory_.read({.address = pc, .width = SharcWidth::wide48}, AccessKind::fetch)});
  }
  visa_code_ = std::move(parcels);
  bind_memory(core);
  static_cast<void>(core.install(image, variant.id));
  application_accesses_ = std::move(application_accesses);
  application_entry_ = application_entry;
  stage_ = application ? Stage::application : Stage::visa;
}

void SharcStartup::prepare_at_pc(sharc::Core &core, unsigned int transport) {
  const auto entry = core.state().registers.pc;
  if (stage_ == Stage::reset) {
    start(core);
  } else if ((stage_ == Stage::boot && entry == loader_entry) ||
             (stage_ == Stage::loader_setup && entry == stream_entry) ||
             (stage_ == Stage::loader && entry == finalizer_entry)) {
    enter_loader(core);
  } else if ((stage_ == Stage::finalizer_irq || stage_ == Stage::foreground) &&
             entry >= foreground_entry && entry < foreground_end) {
    prepare_foreground(core);
  } else if ((stage_ == Stage::foreground && entry == foreground_end) ||
             (stage_ == Stage::visa && entry == visa_second_call)) {
    prepare_visa(core, transport);
  }
}

std::optional<AccessKind> SharcStartup::issue_application_access(std::uint32_t pc) {
  if (const auto pending = iop_.state().request) {
    if (pending->pc != pc) { throw std::logic_error("SHARC PC changed during a held IOP access"); }
    return pending->operation;
  }
  const auto access = std::ranges::find(application_accesses_, pc, &sharc::AbsoluteDataAccess::pc);
  if (access == application_accesses_.end()) { return {}; }
  const auto operation = access->write ? AccessKind::write : AccessKind::read;
  iop_.issue({.pc = pc,
              .address = access->address,
              .operation = operation,
              .delivery_cycles = access->write ? iop_write_cycles : iop_read_cycles});
  return operation;
}

void SharcStartup::advance_application_devices(std::uint32_t cycles) {
  for (std::uint32_t cycle = 0; cycle < cycles; ++cycle) {
    // The elapsed interval ages a previous delivery. A write arriving on
    // the following edge starts with its full PCLK effect delay.
    if (power_.enabled(SharcClockGate::dai)) { dai_enable_.advance_half_pclk(1); }
    power_.advance_half_pclk(1);
    iop_.tick();
  }
}

SharcStartup::ApplicationIo SharcStartup::advance_application_access(std::uint32_t pc) {
  const auto operation = issue_application_access(pc);
  if (!operation || !iop_.waiting()) { return ApplicationIo::instruction; }
  advance_application_devices(1);
  // A read retires on its response clock. A write still takes its own issue clock.
  return *operation == AccessKind::read && iop_.ready() ? ApplicationIo::read_response
                                                        : ApplicationIo::waiting;
}

std::uint64_t SharcStartup::advance(sharc::Core &core, unsigned int transport) try {
  prepare_at_pc(core, transport);
  if (stage_ == Stage::finalizer && core.interrupt_latched(spi_interrupt.source) &&
      core.interrupt_ready(spi_interrupt)) {
    return enter_spi_interrupt(core, transport);
  }
  const bool bypassed = (clock_.state().control & pll_bypass) != 0;
  clock_access_ = false;
  device_fault_ = {};
  const auto pc = core.state().registers.pc;
  memory_.set_pc(pc);
  const auto arm_cycles_per_dsp_cycle = bypassed ? arm_cycles_per_clkin : 1U;
  const auto application_io =
      stage_ == Stage::application ? advance_application_access(pc) : ApplicationIo::instruction;
  if (application_io == ApplicationIo::waiting) {
    clock_.advance({.core_cycles = 1, .clkin_cycles = bypassed ? 1U : 0U});
    return arm_cycles_per_dsp_cycle;
  }
  memory_.begin_instruction();
  clock_.begin_instruction();
  if (stage_ >= Stage::finalizer) { control_.begin_core_instruction(); }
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
  if (stage_ >= Stage::finalizer) { control_.commit_core_instruction(); }
  const auto clocks = static_cast<std::uint32_t>(result.progress.base_cycles);
  if (!clock_access_) {
    clock_.advance({.core_cycles = clocks, .clkin_cycles = bypassed ? clocks : 0});
  }
  if (stage_ == Stage::application) {
    advance_application_devices(
        clocks - static_cast<unsigned int>(application_io == ApplicationIo::read_response));
  }
  return result.progress.base_cycles * arm_cycles_per_dsp_cycle;
} catch (...) {

  memory_.abort_instruction();
  clock_.abort_instruction();
  if (stage_ >= Stage::finalizer) { control_.abort_core_instruction(); }
  throw;
}

bool SharcStartup::read(void *owner,
                        sharc::MemorySpace space,
                        sharc::MemoryView view,
                        std::uint32_t address,
                        std::uint64_t &value) noexcept {
  const auto access = startup_access(space, view, address);
  if (!access) { return false; }
  auto &dsp = *static_cast<SharcStartup *>(owner);
  try {
    if (pmctl_access(space, address)) {
      value = dsp.clock_.read(clock_register);
      dsp.clock_access_ = true;
      return true;
    }
    dsp.check_bound_data_width(*access);
    value = dsp.memory_.read(*access);
    return true;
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
    if (stage_ != Stage::foreground && access.address >= normal_ram_first) {
      check_code_alias(access, stage_ == Stage::visa, application_entry_);
    }
    check_bound_data_width(access);
    memory_.write(access, value);
    return true;
  } catch (...) {
    device_fault_ = std::current_exception();
    return false;
  }
}

void SharcStartup::check_bound_data_width(SharcAccess access) const {
  if (stage_ >= Stage::foreground && normal_ram_address(access.address) &&
      (access.width == SharcWidth::normal32 || access.width == SharcWidth::extended40) &&
      access.width != control_.data_width(access.address)) {
    throw std::runtime_error("SHARC data access exceeds the installed SYSCTL width profile");
  }
}

}
