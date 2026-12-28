// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/audio_clock.hpp"
#include "vi/board/cs3_command_port.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/board/sharc_word_exchange.hpp"
#include "vi/dsp/execution.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/sharc_startup.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t entry = 0x8c000;
constexpr std::uint32_t visa_wait = 0x1c47d7;
constexpr std::array<std::uint32_t, 2> sport_vectors{0x8c038, 0x8c044};
constexpr std::array<std::uint16_t, 3> wait_branch{0x073e, 0, 0};
constexpr std::uint32_t ram = 0x92000;
constexpr std::uint32_t dai_pin = 0x2460;
constexpr std::uint64_t load_indexed = 0xa00000000000;
constexpr std::uint64_t store_indexed = 0xa10000000000;
constexpr std::uint64_t read_absolute = 0x100000000000;
constexpr std::uint64_t nop = 0;
constexpr std::size_t word_bytes = 6;
constexpr unsigned int word_parcels = 3;
constexpr unsigned int parcel_bits = std::numeric_limits<std::uint16_t>::digits;
constexpr std::uint32_t first_word = 0x12345678;
constexpr std::uint32_t peer_word = 0x87654321;
constexpr std::uint32_t dma_word = 0xabcdef01;
constexpr unsigned int midi_event = 9;
constexpr std::uint64_t first_tick = 100;
constexpr std::uint64_t peer_tick = 101;
constexpr std::uint64_t io_deadline = 106;
constexpr unsigned int prefix_clocks = 3;
constexpr std::uint32_t iop_pc = entry + 4;
constexpr std::array words{nop, load_indexed, nop, store_indexed | 1, read_absolute | dai_pin, nop};

void require(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
}

sharc::CodeImage program(std::span<const std::uint64_t> instructions) {
  sharc::CodeVariant variant;
  variant.entries = {entry};
  auto &span =
      variant.spans.emplace_back(entry, sharc::InstructionSet::isa, std::vector<std::uint16_t>{});
  for (const auto word : instructions) {
    for (auto parcel = word_parcels; parcel != 0; --parcel) {
      span.parcels.push_back(static_cast<std::uint16_t>(word >> ((parcel - 1) * parcel_bits)));
    }
  }
  variant.layout.regions = {{.space = sharc::MemorySpace::program,
                             .view = sharc::MemoryView::instruction,
                             .first = entry,
                             .count = instructions.size(),
                             .byte_stride = word_bytes,
                             .writable = false,
                             .initialized = true},
                            {.first = ram, .count = 2, .storage_id = 1, .byte_stride = 4}};
  variant.layout.ordinary_regions = true;
  return {.variants = {variant}, .transitions = {}};
}

void give_dma_input(SharcMemory &memory) {
  const SharcMemoryRequest dma{
      .access = {.address = ram}, .kind = AccessKind::write, .value = dma_word};
  SharcMemoryBus bus(memory, SharcPeripheralPhase::active);
  bus.request(SharcMemoryMaster::io0, dma);
  bus.advance();
  require(bus.grant(SharcMemoryMaster::io0) == dma &&
              bus.execute(SharcMemoryMaster::io0) == dma_word,
          "The real IOD0 memory grant did not deliver the replacement word");
}

} // namespace

struct SharcOwnerFixture {
  static void verify_buffered_limit() {
    constexpr std::uint32_t launch = 8;
    constexpr std::uint32_t end = 32;
    SharcWordExchange exchange;
    exchange.append({.launch = launch, .complete = end, .host = 0}, end);
    SharcExecution::DmaWindow window{.cadence = DspCadence({.numerator = 1, .denominator = 1}),
                                     .cursor = 0,
                                     .start = 0,
                                     .link = {.limit = end},
                                     .clocks = end,
                                     .exchange = &exchange};
    const auto limit = [&](std::uint32_t dma) {
      return SharcExecution::buffered_limit(window, launch, dma);
    };
    require(limit(end) == launch, "An unpublished launch crossed its deadline");
    window.published = SharcTdmWords{};
    require(limit(end) == launch + 2 && limit(launch) == launch && limit(launch + 1) == launch + 1,
            "A buffered launch crossed a competing DMA or its earliest refill");
    window.link.stereo_completion = launch + 1;
    require(limit(end) == launch + 1, "The stereo completion lost priority");
    window.link.stereo_start = launch;
    require(limit(end) == launch, "The simultaneous stereo start lost priority");
    window.link = {.limit = end, .completion = launch + 1};
    require(limit(end) == launch + 1, "A buffered launch crossed an input deadline");
    ++window.received;
    require(limit(end) == launch, "A completed exchange extended the native grant");
  }

  static void verify_shaper_write_guard() {
    constexpr std::uint32_t shaper_first = 0x1c126f;
    constexpr std::uint32_t shaper_last = 0x1c2767;
    constexpr std::uint32_t unprepared = 0x1c3000;
    constexpr std::uint16_t before = 0x1234;
    constexpr std::uint16_t after = 0x5678;
    constexpr std::array protected_accesses{
        SharcAccess{.address = shaper_first, .width = SharcWidth::short16},
        SharcAccess{.address = shaper_last, .width = SharcWidth::short16},
        // Each endpoint word covers a protected halfword at the edge of the range.
        SharcAccess{.address = shaper_first / 2, .width = SharcWidth::normal32},
        SharcAccess{.address = shaper_last / 2, .width = SharcWidth::normal32},
        SharcAccess{.address = 0xe0938, .width = SharcWidth::normal32},
        SharcAccess{.address = 0xe0625, .width = SharcWidth::wide48}};
    constexpr SharcAccess outside{.address = unprepared, .width = SharcWidth::short16};
    McuStartupIo board(PllResetCause::power_on);
    for (unsigned int transport = 0; transport < board.dsp_devices_.size(); ++transport) {
      auto &dsp = board.dsp_devices_.at(transport);
      dsp.startup().stage_ = SharcStartup::Stage::application;
      dsp.startup().application_transport_ = transport;
      dsp.startup().sport_installed_ = true;
      for (const auto target : protected_accesses) {
        dsp.memory().write(target, before);
        dsp.startup().device_fault_ = {};
        const auto space = target.width == SharcWidth::wide48 ? sharc::MemorySpace::program
                                                              : sharc::MemorySpace::data;
        require(!dsp.startup().write(space, target, after) && dsp.startup().device_fault_,
                "The SPORT shaper code was writable through a physical alias");
        try {
          std::rethrow_exception(dsp.startup().device_fault_);
        } catch (const std::runtime_error &error) {
          require(std::string_view(error.what()).ends_with("aliases prepared instructions"),
                  "The write failed for a reason other than prepared instruction protection");
        }
        require(dsp.memory().read(target) == before, "A rejected write changed the shaper backing");
      }
      require(dsp.startup().write(sharc::MemorySpace::data, outside, after) &&
                  dsp.memory().read(outside) == after,
              "The SPORT code guard blocked an unrelated bank 3 data write");
    }
  }

  static sharc::CodeImage wait_program(std::uint32_t vector) {
    sharc::CodeVariant variant;
    variant.entries = {visa_wait};
    variant.spans = {
        {.address = vector, .parcels = {0, 0, 0}},
        {.address = visa_wait,
         .instruction_set = sharc::InstructionSet::visa,
         .parcels = std::vector<std::uint16_t>(wait_branch.begin(), wait_branch.end())}};
    variant.layout.regions = {{.space = sharc::MemorySpace::program,
                               .view = sharc::MemoryView::instruction,
                               .first = vector,
                               .count = 1,
                               .byte_stride = word_bytes,
                               .writable = false,
                               .initialized = true},
                              {.space = sharc::MemorySpace::program,
                               .view = sharc::MemoryView::short_instruction,
                               .first = visa_wait,
                               .count = wait_branch.size(),
                               .storage_id = 1,
                               .byte_stride = sizeof(std::uint16_t),
                               .writable = false,
                               .initialized = true}};
    return {.variants = {std::move(variant)}, .transitions = {}};
  }

  static void verify_loader_interval() {
    constexpr std::array sequence{nop, nop, nop, nop};
    constexpr auto deadline = prefix_clocks;
    auto image = program(sequence);
    image.variants.front().owner_boundaries = {entry + 1};
    const auto native = sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
    SharcExecution dsp;
    dsp.bind();
    auto &startup = dsp.startup();
    startup.stage_ = SharcStartup::Stage::loader;
    for (unsigned offset = 0; offset < sequence.size(); ++offset) {
      startup.bind_word({.address = entry + offset, .value = nop});
    }
    sharc::Core core;
    startup.bind_memory(core);
    core.reset(entry);
    static_cast<void>(core.install(native, 0));
    SharcExecution::Effect effect{.core = core,
                                  .transport = 0,
                                  .released = false,
                                  .deadline_distance = deadline,
                                  .audio_clock = {},
                                  .inputs_published = true};
    dsp.publish_effect(effect);
    require(effect.elapsed == deadline && core.state().registers.pc == entry + prefix_clocks &&
                core.state().progress.instructions == prefix_clocks,
            "The loader must cross a private boundary and stop at the input deadline");
  }

  static void verify_store_before_fault(SharcStartup::Stage stage) {
    constexpr std::array sequence{load_indexed, store_indexed | 1, load_indexed | 2, nop};
    McuStartupIo board(PllResetCause::power_on);
    auto &dsp = board.dsp_devices_.front();
    auto &startup = dsp.startup();
    startup.stage_ = stage;
    dsp.memory().write({.address = ram}, first_word);
    dsp.memory().write({.address = ram + 1}, peer_word);
    const auto native =
        sharc::Core::compile(program(sequence), {.callbacks = {}, .owner_io_boundaries = true});
    for (std::size_t offset = 0; offset < sequence.size(); ++offset) {
      startup.bind_word(
          {.address = entry + static_cast<std::uint32_t>(offset), .value = sequence[offset]});
    }
    sharc::Core core;
    startup.bind_memory(core);
    core.reset(entry);
    static_cast<void>(core.install(native, 0));
    auto registers = core.registers();
    registers.dag[0][0].index = ram;
    core.set_registers(registers);
    try {
      if (stage == SharcStartup::Stage::application) {
        static_cast<void>(
            startup.run_native_until(core, {.transport = 0, .cycles = prefix_clocks}));
      } else {
        constexpr std::uint64_t bypass = 8;
        static_cast<void>(
            startup.advance(core, {.transport = 0, .cycles = prefix_clocks * bypass}));
      }
    } catch (const std::runtime_error &) {
      require(core.state().has_fault && core.state().registers.pc == entry + 2 &&
                  core.state().progress.instructions == 2 && !dsp.memory().active(),
              "The native access fault lost its exact instruction boundary");
      require(dsp.memory().read({.address = ram + 1}) == first_word,
              "A subsequent access fault rolled back a retired native store");
      return;
    }
    throw std::runtime_error("A native load escaped its declared SRAM region");
  }

  static void verify_vector_alias(unsigned transport) {
    // Each aligned 48-bit vector occupies a full word and the low half
    // of its neighbour. Both normal words must stay on the checked path.
    constexpr std::array<std::uint32_t, 2> first_words{0x92054, 0x92066};
    const auto first = first_words.at(transport);
    constexpr unsigned count = 5;
    McuStartupIo board(PllResetCause::power_on);
    auto &dsp = board.dsp_devices_.at(transport);
    for (unsigned index = 0; index < count; ++index) {
      dsp.memory().write({.address = first + index}, index);
    }
    auto &startup = dsp.startup();
    startup.native_banks_ = dsp.memory().initialized_word_banks();
    sharc::VariantLayout layout{
        .regions = {{.first = first, .count = count},
                    {.space = sharc::MemorySpace::program, .first = first, .count = count}},
        .ordinary_regions = true};
    startup.add_application_sram(layout, transport);
    require(layout.regions.size() == 4 && layout.journal_mixed_stores,
            "The application layout did not split the protected vector");
    for (const auto &region : layout.regions) {
      if (region.initialized) {
        require(region.first == first + 2 && region.count == count - 2 &&
                    region.byte_offset == 2 * sizeof(std::uint32_t) && !region.write_via_io,
                "The direct SRAM view included an instruction alias or used the wrong offset");
      } else {
        require(region.first == first && region.count == 2,
                "The checked SRAM view must cover both halves of a prepared vector");
      }
    }
  }

  static void verify_native_sram(bool direct) {
    constexpr std::array native_words{load_indexed, store_indexed | 1, load_indexed | 1, nop};
    constexpr unsigned raw_word_shift = 8;
    McuStartupIo board(PllResetCause::power_on);
    auto &dsp = board.dsp_devices_.front();
    auto &startup = dsp.startup();
    startup.stage_ = SharcStartup::Stage::application;
    dsp.memory().write({.address = ram}, first_word);
    dsp.memory().write({.address = ram + 1}, 0);
    startup.native_banks_ = dsp.memory().initialized_word_banks();
    require(startup.native_banks_.size() == 1 && startup.native_banks_.front().first == ram &&
                startup.native_banks_.front().words.size() == 2,
            "The native word bank includes SRAM with unknown bits");
    auto image = program(native_words);
    auto &layout = image.variants.front().layout;
    auto pm = layout.regions.back();
    pm.space = sharc::MemorySpace::program;
    layout.regions.push_back(pm);
    if (direct) {
      startup.add_application_sram(layout, 0);
    } else {
      startup.add_application_sram(layout);
    }
    require(layout.regions[1].storage_id == layout.regions[2].storage_id &&
                layout.regions[1].write_via_io == !direct &&
                layout.regions[2].write_via_io == !direct && layout.journal_mixed_stores == direct,
            "PM and DM need the same physical bank and store policy");
    const auto native = sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
    for (std::size_t offset = 0; offset < native_words.size(); ++offset) {
      startup.bind_word(
          {.address = entry + static_cast<std::uint32_t>(offset), .value = native_words[offset]});
    }
    sharc::Core core;
    startup.bind_memory(core);
    core.reset(entry);
    static_cast<void>(core.install(native, 0));
    auto registers = core.registers();
    registers.dag[0][0].index = ram;
    core.set_registers(registers);

    give_dma_input(dsp.memory());
    const auto result = startup.run_native_until(core, {.transport = 0, .cycles = prefix_clocks});
    require(result.preserves_dma_schedule && result.instructions == prefix_clocks &&
                result.ram_packets == (direct ? 0U : 1U) &&
                startup.native_banks_.front().words[1] == dma_word &&
                core.registers().pe[0].data[0][0] == (std::uint64_t{dma_word} << raw_word_shift),
            "Native reads did not observe the DMA and the preceding RAM store");
    require(dsp.memory().read({.address = ram + 1}) == dma_word,
            "The committed store was not visible through the physical bank");
  }

  static void verify_visa_sram() {
    McuStartupIo board(PllResetCause::power_on);
    auto &dsp = board.dsp_devices_.front();
    auto &startup = dsp.startup();
    constexpr auto first = visa_wait / 2;
    constexpr std::uint32_t branch_word = 0x073e0000;
    dsp.memory().write({.address = first}, branch_word);
    dsp.memory().write({.address = first + 1}, 0);
    startup.native_banks_ = dsp.memory().initialized_word_banks();
    auto image = wait_program(sport_vectors.front());
    auto &variant = image.variants.front();
    variant.layout.ordinary_regions = true;
    auto &regions = variant.layout.regions;
    regions.pop_back();
    regions.push_back({.first = first, .count = 2, .byte_stride = 4});
    regions.push_back(
        {.space = sharc::MemorySpace::program, .first = first, .count = 2, .byte_stride = 4});
    startup.add_application_sram(variant.layout);
    const auto packed = startup.map_visa(variant);
    const auto &code = regions.back();
    require(packed.empty() && code.storage_id == regions[1].storage_id &&
                code.storage_id == regions[2].storage_id && code.byte_offset == 2 &&
                !code.writable && code.count == wait_branch.size(),
            "Odd VISA entry must share the high halfword with both normal word views");
    const auto native = sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
    sharc::Core core;
    startup.bind_memory(core);
    core.reset(visa_wait, sharc::InstructionSet::visa);
    static_cast<void>(core.install(native, 0));
    SharcMemoryBus bus(dsp.memory(), SharcPeripheralPhase::active);
    bus.request(SharcMemoryMaster::io0,
                {.access = {.address = first}, .kind = AccessKind::write, .value = 0});
    bus.advance();
    static_cast<void>(bus.execute(SharcMemoryMaster::io0));
    try {
      static_cast<void>(core.install(native, 0));
    } catch (const sharc::PreparationError &error) {
      require(error.fault().reason == sharc::FaultReason::invalid_image &&
                  error.fault().address == visa_wait,
              "The native image must report the first DMA-modified instruction");
      return;
    }
    throw std::runtime_error("The VISA instruction view missed a normal-word DMA write");
  }

  static void verify_sram_paths() {
    verify_visa_sram();
    verify_store_before_fault(SharcStartup::Stage::application);
    verify_store_before_fault(SharcStartup::Stage::loader);
    verify_loader_interval();
    verify_vector_alias(0);
    verify_vector_alias(1);
    verify_native_sram(false);
    verify_native_sram(true);
  }

  static void verify_boot_peripheral_spans() {
    SharcExecution batched;
    SharcExecution stepped;
    const auto compare = [&](std::uint32_t clocks) {
      auto &left = batched.application();
      auto &right = stepped.application();
      left.advance(clocks);
      for (unsigned clock = 0; clock < clocks; ++clock) { right.advance(1); }
      require(left.source_clock_ == right.source_clock_ &&
                  left.pcg_.snapshot() == right.pcg_.snapshot() &&
                  left.power_.state() == right.power_.state() &&
                  left.iop_.state().clocks == right.iop_.state().clocks &&
                  left.iop_.delivery_in() == right.iop_.delivery_in(),
              "Grouping setup clocks changed a PCG source, gate or IOP deadline");
    };
    const auto post = [](SharcExecution &owner, std::uint32_t address, std::uint32_t value) {
      const std::array accesses{
          sharc::AbsoluteDataAccess{.pc = entry, .address = address, .write = true}};
      auto &io = owner.application();
      auto &memory = owner.memory();
      io.bind_accesses(accesses);
      memory.set_pc(entry);
      require(io.before_instruction(entry) == SharcApplicationIo::Cycle::instruction,
              "The setup IOP store did not issue");
      memory.begin_instruction();
      memory.write({.address = address}, value);
      memory.commit_instruction();
    };
    const auto publish = [&](std::uint32_t address, std::uint32_t value) {
      post(batched, address, value);
      post(stepped, address, value);
      const auto due = batched.application().iop_.delivery_in();
      require(due.has_value() && *due >= 2, "The setup IOP store has no future delivery");
      compare(static_cast<std::uint32_t>(*due - 1));
      require(batched.application().iop_.delivery_in() == 1,
              "The setup IOP store crossed its first observable clock");
      compare(1);
      require(!batched.application().iop_.delivery_in(), "The due setup IOP store did not publish");
    };
    constexpr std::uint32_t inactive_span = 193;
    compare(inactive_span);
    constexpr SharcClockRatio ratio{.numerator = 8};
    for (auto *owner : {&batched, &stepped}) { owner->application().bind_source_clock(ratio); }
    compare(inactive_span);
    constexpr std::uint32_t clock_control = 0x24c1;
    constexpr std::uint32_t frame_control = 0x24c0;
    constexpr std::uint32_t clock_enable = 1U << 31;
    constexpr std::uint32_t divider = 7;
    publish(clock_control, divider);
    publish(frame_control, clock_enable);
    compare(inactive_span);
    require(batched.application().pcg_.signals(0).clock.has_value(),
            "The authored internal clock divider never produced a sample");
    publish(sharc_pmctl1_word, static_cast<std::uint32_t>(SharcClockGate::dai));
    compare(inactive_span);
    require(!batched.application().power_.enabled(SharcClockGate::dai),
            "The posted power control did not gate DAI");
    publish(sharc_pmctl1_word, 0);
    compare(inactive_span);
    require(batched.application().power_.enabled(SharcClockGate::dai),
            "The DAI clock was not reenabled at its gated phase");
  }

  static void verify_boot_flag_poll() {
    constexpr auto poll = entry + 1;
    constexpr std::uint64_t test_pin = 0x148500000001;
    constexpr std::uint64_t repeat = 0x063a00000000 | poll;
    constexpr unsigned period = 6;
    constexpr unsigned branch_clocks = 5;
    constexpr unsigned active_clocks = 3;
    constexpr std::array sequence{nop, test_pin, repeat, nop, nop};
    const auto native =
        sharc::Core::compile(program(sequence), {.callbacks = {}, .owner_io_boundaries = true});
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    auto &owner = board.dsp_devices_.front();
    auto &startup = owner.startup();
    startup.stage_ = SharcStartup::Stage::application;
    for (std::uint32_t offset = 0; offset < sequence.size(); ++offset) {
      startup.bind_word({.address = entry + offset, .value = sequence.at(offset)});
    }
    auto &core = cores.front();
    startup.bind_memory(core);
    core.reset(entry);
    static_cast<void>(core.install(native, 0));
    require(core.run(3).progress.base_cycles == 1 + period && core.registers().pc == poll,
            "The authored FLAG poll did not reach its repeating entry");
    const auto advance = [&](unsigned limit, bool released, bool sampled) {
      SharcExecution::Effect effect{.core = core,
                                    .transport = 0,
                                    .released = released,
                                    .deadline_distance = limit,
                                    .audio_clock = {},
                                    .inputs_published = sampled};
      owner.publish_effect(effect);
      return effect;
    };
    const auto before = core.state().progress;
    require(advance(period, false, true).elapsed == period &&
                core.state().progress.instructions == before.instructions + 2,
            "The first owner grant must execute the native FLAG pair");
    const auto before_flush = core.state().progress;
    const auto deferred = advance(period, false, true);
    require(deferred.elapsed == period && core.state().progress == before_flush,
            "An unchanged turn must defer the owner retirement until observation");
    owner.flush_wait(core);
    const auto acquired = core.state().progress;
    require(acquired.instructions == before_flush.instructions + 2 &&
                acquired.base_cycles == before_flush.base_cycles + period &&
                core.registers().pc == poll,
            "The owner must complete the deferred turn before publishing a DMA boundary");
    constexpr unsigned spi = 2;
    constexpr std::uint64_t spi_wait_turns = 20;
    constexpr auto spi_deadline = first_tick + (spi_wait_turns * period);
    constexpr unsigned peer_dma = 6;
    constexpr unsigned timer = 1;
    board.scheduler_.rearm(spi, spi_deadline);
    board.scheduler_.rearm(peer_dma, first_tick + 1);
    board.scheduler_.rearm(timer, first_tick + 2);
    const auto project = [&] {
      const auto deadline =
          board.project_boot_poll({.transport = 0, .cycles = first_tick}, deferred);
      require(deadline == spi_deadline && core.state().progress == acquired,
              "Projecting the FLAG wait retired code before the next board input");
      board.dsp_issue_[0] = deadline;
    };
    project();
    require(
        !board.resume_boot_polls({.timestamp = first_tick, .source = peer_dma, .sequence = 0}) &&
            !board.resume_boot_polls({.timestamp = first_tick, .source = timer, .sequence = 0}) &&
            board.dsp_issue_[0] == spi_deadline && core.state().progress == acquired,
        "An unrelated receiver or timer shortened the admitted FLAG wait");
    require(board.resume_boot_polls({.timestamp = first_tick, .source = spi, .sequence = 0}) &&
                board.dsp_issue_[0] == first_tick && core.state().progress == acquired,
            "An SPI input at the issue tick must precede the first deferred test");
    board.dsp_issue_[0].reset();
    project();
    board.resume_boot_poll({.transport = 0, .cycles = first_tick + 1}, true);
    require(board.dsp_issue_[0] == first_tick + 1 && core.state().progress == acquired,
            "A FLAG release at the issue tick must preserve the old sample for the test");
    require(advance(1, true, false).elapsed == branch_clocks && core.registers().pc == poll &&
                core.state().progress.instructions == acquired.instructions + 2 &&
                core.state().progress.base_cycles == acquired.base_cycles + period,
            "The owner sampled FLAG before the previous test or truncated the taken refill");
    require(advance(active_clocks, true, true).elapsed == active_clocks &&
                core.registers().pc == poll + 2 &&
                core.state().progress.instructions == acquired.instructions + 4,
            "The first published high sample did not make the original branch fall through");
  }

  static void verify_wait_boundaries() {
    McuStartupIo board(PllResetCause::power_on);
    for (unsigned int transport = 0; transport < sport_vectors.size(); ++transport) {
      const auto vector = sport_vectors.at(transport);
      auto &startup = board.dsp_devices_.at(transport).startup();
      auto active = wait_program(vector);
      startup.application_boundaries(active, transport, true);
      require(active.variants.front().owner_boundaries == std::vector{vector},
              "The already-bound SPORT wait still requires scalar issue");

      auto rebind = wait_program(vector);
      rebind.variants.front().entries.insert(rebind.variants.front().entries.begin(), vector);
      startup.application_boundaries(rebind, transport, false);
      require(rebind.variants.front().owner_boundaries == std::vector{vector, visa_wait},
              "The startup image must still stop before installing the SPORT program");
    }
  }

  static void verify_installed_wait() {
    constexpr auto vector = sport_vectors.front();
    constexpr std::uint64_t branch_period = 4;
    constexpr std::uint64_t branches = 3;
    constexpr auto bound = (branch_period * branches) - 1;
    std::array<std::byte, word_bytes> vector_bytes{};
    auto parcels = wait_branch;
    McuStartupIo board(PllResetCause::power_on);
    auto image = wait_program(vector);
    board.dsp_devices_.front().startup().application_boundaries(image, 0, true);
    const auto native = sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
    sharc::Core core(
        {.regions = {{.storage_id = 0, .bytes = vector_bytes},
                     {.storage_id = 1, .bytes = std::as_writable_bytes(std::span(parcels))}},
         .io = {}});
    core.reset(visa_wait, sharc::InstructionSet::visa);
    static_cast<void>(core.install(native, 0));
    const auto initial = core.save();
    const auto granted = core.run_until_before_io(bound, sharc::OwnerIoPolicy::local_callbacks);
    require(!granted.has_fault && !granted.before_owner_io &&
                granted.progress.instructions == branches &&
                granted.progress.base_cycles == branches * branch_period &&
                granted.last_instruction_start == (branches - 1) * branch_period &&
                core.fixed_point_branch_cycles() == branch_period,
            "The VISA wait lost a branch, its final issue clock or its continuation");
    const auto state = core.state();
    core.restore(initial);
    for (std::uint64_t count = 0; count < branches; ++count) {
      const auto stepped = core.run_until((count + 1) * branch_period);
      require(stepped.progress.instructions == 1 && stepped.progress.base_cycles == branch_period,
              "Ordinary VISA wait timing differs from the documented branch period");
    }
    require(core.state() == state, "Grouping the SPORT wait changed the DSP state");

    couple(board);
    auto &owner = board.dsp_devices_.front();
    owner.bind();
    const auto waiting = core.save();
    constexpr std::uint32_t first_interval = 3;
    constexpr std::uint32_t second_interval = 6;
    require(owner.start({.core = core, .transport = 0, .clocks = first_interval}),
            "The native wait was refused during a quiet interval");
    const auto first = owner.finish();
    require(first.parked && first.elapsed == branch_period && core.state() == state,
            "The parked wait woke early or lost its final branch refill");

    SharcWordExchange exchange;
    exchange.reset();
    const DspCadence cadence(SharcClockRatio{.numerator = 2});
    require(owner.start({.core = core,
                         .transport = 0,
                         .clocks = first_interval,
                         .dma = {{.cadence = cadence,
                                  .cursor = first_tick,
                                  .start = first_tick,
                                  .link = {.limit = second_interval},
                                  .clocks = second_interval,
                                  .exchange = &exchange}}}),
            "The DSP refused a paired wait");
    const auto second = owner.finish();
    require(second.parked && second.elapsed == 2 * branch_period && core.state() == state,
            "The paired wait must keep its branch phase through the DMA window");
    require(!exchange.receive({.receiver = 1, .index = 0}),
            "An idle DSP must close its lane without publishing a word");
    owner.flush_wait(core);
    const auto resumed = core.state();
    core.restore(waiting);
    const auto end = state.progress.base_cycles + (branches * branch_period);
    require(core.run_until(end).progress.instructions == branches && core.state() == resumed,
            "The DSP owner did not retire the complete wait before publication");
  }

  static void couple(McuStartupIo &board) {
    constexpr SharcClockRatio dsp_cadence{.numerator = 2};
    constexpr SharcClockRatio source_cadence{.numerator = 8};
    for (auto &dsp : board.dsp_devices_) {
      dsp.startup().stage_ = SharcStartup::Stage::application;
      dsp.cadence().emplace(dsp_cadence);
      dsp.application().bind_source_clock(source_cadence);
      dsp.start_serial_dma({});
    }
    board.dsp_issue_[0] = first_tick;
    board.dsp_issue_[1] = peer_tick;
  }

  static void queue_midi(McuStartupIo &board, std::uint64_t deadline) {
    constexpr std::uint64_t clocks = 5;
    constexpr std::array<std::uint8_t, 1> midi{0x90};
    board.queue_uart1_receive({.start = deadline - clocks, .cycles_per_byte = clocks}, midi);
  }

  static sharc::NativeImage prepare(McuStartupIo &board,
                                    std::span<const std::uint64_t> instructions,
                                    std::uint32_t owner_pc,
                                    std::uint32_t address = dai_pin,
                                    bool local_cycle_fences = false) {
    auto image = program(instructions);
    board.dsp_devices_.front().application().add_layout(image.variants.front().layout, 1);
    const sharc::AbsoluteDataAccess access{.pc = owner_pc, .address = address};
    const auto operands = sharc::Core::absolute_data_accesses(image);
    require(operands.size() == 1 && operands.front() == access,
            "The static absolute operand scan included an indexed RAM access");
    board.dsp_devices_.front().startup().application_boundaries(image, 0, false);
    require(std::ranges::contains(image.variants.front().owner_boundaries, owner_pc),
            "The posted device access has no prepared owner cut");
    return sharc::Core::compile(
        image,
        {.callbacks = {}, .owner_io_boundaries = true, .local_cycle_fences = local_cycle_fences});
  }

  static void bind_owner(McuStartupIo &board,
                         std::size_t owner,
                         const sharc::NativeImage &native,
                         std::span<const std::uint64_t> instructions) {
    constexpr std::array input{first_word, peer_word};
    auto &dsp = board.dsp_devices_[owner];
    auto &core = board.dsps_->at(owner);
    auto &startup = dsp.startup();
    startup.stage_ = SharcStartup::Stage::application;
    for (std::size_t offset = 0; offset < instructions.size(); ++offset) {
      startup.bind_word(
          {.address = entry + static_cast<std::uint32_t>(offset), .value = instructions[offset]});
    }
    startup.bind_memory(core);
    core.reset(entry);
    static_cast<void>(core.install(native, 0));
    auto registers = core.registers();
    registers.dag[0][0].index = ram;
    core.set_registers(registers);
    dsp.memory().write({.address = ram}, input[owner]);
    dsp.memory().write({.address = ram + 1}, 0);
    dsp.cadence().emplace(SharcClockRatio{.numerator = 2});
    dsp.application().bind_accesses(native.absolute_data_accesses());
    const auto first_issue = core.state().progress.base_cycles + 1;
    require(core.run_until(first_issue).progress.instructions == 1 &&
                core.registers().pc == entry + 1,
            "The authored entry NOP did not reach the application continuation");
  }

  static void bind(McuStartupIo &board,
                   const sharc::NativeImage &native,
                   std::span<const std::uint64_t> instructions) {
    for (std::size_t owner = 0; owner < board.dsp_devices_.size(); ++owner) {
      bind_owner(board, owner, native, instructions);
    }
  }

  static void verify_local_control_resume() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    auto image = program(words);
    auto &dsp = board.dsp_devices_.front();
    dsp.application().add_layout(image.variants.front().layout, 1);
    constexpr auto control_pc = entry + 2;
    image.variants.front().owner_boundaries = {control_pc, iop_pc};
    const auto native = sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
    bind(board, native, words);
    couple(board);
    auto &startup = dsp.startup();
    startup.sport_installed_ = true;
    auto &core = cores.front();
    SharcStartup::Window window{.transport = 0, .cycles = prefix_clocks};
    const auto prefix = startup.execute_private_interval(core, window);
    require(prefix.instructions == 1 && prefix.control_pending && !prefix.needs_effect &&
                core.state().registers.pc == control_pc,
            "The local control boundary was lost after the SRAM load");
    window.control_pending = prefix.control_pending;
    const auto control = startup.execute_private_interval(core, window);
    require(control.instructions == 1 && !control.control_pending && !control.needs_effect &&
                core.state().registers.pc == control_pc + 1,
            "The local control publication crossed the following store");
    window.control_pending = control.control_pending;
    const auto store = startup.execute_private_interval(core, window);
    require(store.instructions == 1 && !store.control_pending && store.needs_effect &&
                core.state().registers.pc == iop_pc &&
                dsp.memory().read({.address = ram + 1}) == first_word,
            "The mapped read must remain a shared boundary after the store");
  }

  static void verify_masked_interrupt_window() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, words, iop_pc);
    bind(board, native, words);
    couple(board);
    auto &core = cores.front();
    auto &startup = board.dsp_devices_.front().startup();
    constexpr std::uint8_t dai_interrupt_source = 13;
    constexpr std::uint32_t interrupt_enable = 1U << 12;
    constexpr std::uint32_t dai_mask = 1U << dai_interrupt_source;
    constexpr SharcStartup::Window window{.transport = 0, .cycles = prefix_clocks};
    core.latch_interrupt(dai_interrupt_source);
    auto registers = core.registers();
    registers.mode1 &= ~interrupt_enable;
    registers.imask |= dai_mask;
    core.set_registers(registers);
    require(core.interrupt_latched(dai_interrupt_source) &&
                startup.application_window_limit(core, window) == prefix_clocks,
            "A globally masked interrupt blocked native work before the next owner event");
    registers.mode1 |= interrupt_enable;
    registers.imask &= ~dai_mask;
    core.set_registers(registers);
    require(core.interrupt_latched(dai_interrupt_source) &&
                startup.application_window_limit(core, window) == prefix_clocks,
            "An individually masked interrupt blocked the native owner window");
    registers.imask |= dai_mask;
    core.set_registers(registers);
    require(core.interrupt_latched(dai_interrupt_source) &&
                startup.application_window_limit(core, window) == 0,
            "Opening the interrupt mask lost the queued owner event");
  }

  static void verify_sampled_requests_during_owner_window() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, words, iop_pc);
    bind(board, native, words);
    couple(board);
    auto &application = board.dsp_devices_.front().application();
    auto &startup = board.dsp_devices_.front().startup();
    auto &core = cores.front();

    constexpr MemoryAccess dai_rising{.address = 4, .size = 4};
    constexpr MemoryAccess picr0{.address = 0, .size = 4};
    constexpr std::uint32_t idp0_event = 1U << 10;
    constexpr std::uint32_t dai_low_source = 12;
    constexpr unsigned int p2_shift = 10;
    constexpr std::uint8_t dai_interrupt_source = 13;
    constexpr std::uint32_t dai_mask = 1U << dai_interrupt_source;
    constexpr std::uint32_t interrupt_enable = 1U << 12;
    constexpr SharcStartup::Window window{.transport = 0, .cycles = 2};
    application.dai_interrupt_.write(dai_rising, idp0_event);
    application.picr_.write(picr0, dai_low_source << p2_shift);
    application.dai_interrupt_.complete_idp_dma(1);
    require(application.dai_low_p2_pending(), "The authored IDP completion missed its PICR route");
    auto registers = core.registers();
    registers.mode1 &= ~interrupt_enable;
    core.set_registers(registers);
    const auto initial = core.save();
    require(!core.interrupt_latched(dai_interrupt_source) &&
                startup.application_window_limit(core, window) == window.cycles &&
                !core.interrupt_latched(dai_interrupt_source),
            "The masked DAI request changed its latch before native ownership");
    const auto masked = startup.run_native_until(core, window);
    require(masked.instructions == window.cycles && core.interrupt_latched(dai_interrupt_source),
            "The native owner missed sampling the pending DAI request");
    core.restore(initial);
    auto resumed = window;
    resumed.resume_requests = startup.native_resume_requests(core, window.transport);
    require(resumed.resume_requests && resumed.resume_requests->dai &&
                !resumed.resume_requests->sport && !core.interrupt_latched(dai_interrupt_source),
            "Native resumption did not retain the masked DAI request for issue");
    const auto continued = startup.execute_private_interval(core, resumed);
    require(continued.instructions == window.cycles && core.interrupt_latched(dai_interrupt_source),
            "Native resumption missed the masked DAI request");
    core.restore(initial);

    registers.mode1 |= interrupt_enable;
    registers.imask |= dai_mask;
    core.set_registers(registers);
    require(startup.application_window_limit(core, window) == 0 &&
                !startup.native_resume_requests(core, 0) &&
                !core.interrupt_latched(dai_interrupt_source),
            "A new eligible DAI interrupt was admitted into a native window");
    registers.imaskp |= dai_mask;
    core.set_registers(registers);
    require(startup.application_window_limit(core, window) == window.cycles,
            "An in-service DAI request blocked its native handler");
    const auto in_service = startup.run_native_until(core, window);
    require(in_service.instructions == window.cycles &&
                !core.interrupt_latched(dai_interrupt_source),
            "Sampling an in-service request created a second interrupt latch");
  }

  static void verify_command_receivers() {
    McuStartupIo vm(PllResetCause::power_on);
    constexpr unsigned cs3 = 12;
    constexpr std::uint64_t word_interval = 64;
    constexpr auto end = first_tick + (2 * word_interval);
    vm.word_serial_cursor_ = first_tick;
    vm.scheduler_.rearm(cs3, first_tick);
    auto &port = vm.cs3_command_;
    const auto post = [&](unsigned index) {
      port.begin_instruction();
      port.write({.address = index * Cs3CommandPort::port_stride, .size = 4}, first_word);
      port.commit_instruction();
    };
    post(1);
    require(vm.sharc_peer_deadline(end, true, 0) == end &&
                vm.sharc_peer_deadline(end, true, 1) == first_tick + 1,
            "The first word should bound its receiver after the simultaneous issue");
    post(0);
    require(vm.sharc_peer_deadline(end, true, 0) == first_tick + word_interval + 1 &&
                vm.sharc_peer_deadline(end, true, 1) == first_tick + 1 &&
                vm.sharc_peer_deadline(end, true) == first_tick,
            "Both receivers should issue before delivery with paired DMA fenced at the first word");
  }

  static void verify_selected_receiver() {
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto native = prepare(vm, words, iop_pc);
    bind(vm, native, words);
    couple(vm);
    constexpr unsigned spi = 2;
    constexpr auto arrival = first_tick + 1;
    auto &receiver = vm.dsp_devices_.front();
    vm.spi_bus_.release_receiver(receiver.spi());
    constexpr std::uint32_t bank2_direction = 0x38;
    constexpr unsigned select0 = 11;
    constexpr std::uint32_t inputs = 0xffff;
    vm.gpio_.write({.address = bank2_direction, .size = 2}, inputs ^ (1U << select0));
    vm.spi_bus_.observe_character_selects();
    require(vm.spi_bus_.routed(0) && !vm.spi_bus_.routed(1), "Incorrect ARM SPI route");
    vm.word_serial_cursor_ = first_tick;
    vm.scheduler_.rearm(spi, arrival);
    queue_midi(vm, io_deadline);
    require(vm.run_sharc_owners(io_deadline) && cores.front().state().registers.pc == entry + 2 &&
                cores.back().state().registers.pc == iop_pc &&
                vm.scheduler_.state().sources[spi].next == arrival,
            "An SPI delivery must stop the selected DSP and preserve the peer's private interval");
  }

  static void verify_owner_publication() {
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto native = prepare(vm, words, iop_pc);
    bind(vm, native, words);
    couple(vm);
    queue_midi(vm, io_deadline);
    require(vm.run_sharc_owners(io_deadline) && cores.front().state().registers.pc == iop_pc &&
                cores.back().state().registers.pc == iop_pc,
            "The SHARC owners did not execute up to the peer publication");
    require(vm.dsp_devices_.front().memory().read({.address = ram + 1}) == first_word &&
                vm.dsp_devices_.back().memory().read({.address = ram + 1}) == peer_word &&
                vm.scheduler_.state().sources[midi_event].next == io_deadline,
            "An SRAM publication changed the other owner or the MIDI effect");
  }

  static void verify_dma_status_delivery() {
    McuStartupIo vm(PllResetCause::power_on);
    couple(vm);
    auto &io = vm.dsp_devices_.front().application();
    auto &sport = io.sports_.front();
    auto &lane = sport.dma(SharcSportChannel::b);
    lane.write({.address = 0, .size = 4}, ram);
    lane.write({.address = 4, .size = 4}, 1);
    lane.write({.address = 8, .size = 4}, 1);
    require(io.advance_quiet_application(32) && io.dma_status_.remaining == 0,
            "Quiet DMA status did not settle");
    lane.begin_instruction();
    lane.configure({.enabled = true});
    lane.abort_instruction();
    require(io.dma_status_.remaining == 0, "Aborted configuration scheduled status");
    lane.begin_instruction();
    lane.configure({.enabled = true});
    lane.commit_instruction();
    constexpr auto active = 1U << 25;
    require(io.advance_quiet_application(1) && sport.dma_status() == 0 &&
                io.advance_quiet_application(1) && sport.dma_status() == active,
            "DMA channel B activation lost its status delay");
    lane.configure({});
    require(io.advance_quiet_application(1) && sport.dma_status() == active &&
                io.advance_quiet_application(32) && sport.dma_status() == 0 &&
                io.dma_status_.remaining == 0,
            "DMA stop failed to publish through a long native interval");
  }

  static void verify_private_refill_before_io(bool local_cycle_fences) {
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto native = prepare(vm, words, iop_pc, dai_pin, local_cycle_fences);
    bind_owner(vm, 0, native, words);
    couple(vm);
    auto &owner = vm.dsp_devices_.front();
    auto &core = cores.front();
    if (local_cycle_fences) {
      owner.startup().application_transport_ = 0;
      owner.startup().sport_installed_ = true;
    }
    auto &lane = owner.application().sports_.front().dma(SharcSportChannel::a);
    lane.write({.address = 0, .size = 4}, ram + 1);
    lane.write({.address = 4, .size = 4}, 1);
    lane.write({.address = 8, .size = 4}, 1);
    lane.configure({.enabled = true, .transmit = true});
    constexpr unsigned window = prefix_clocks + 2;
    const DspCadence cadence(SharcClockRatio{.numerator = 2});
    require(owner.start({.core = core,
                         .transport = 0,
                         .clocks = 1,
                         .dma = {{.cadence = cadence,
                                  .cursor = first_tick,
                                  .start = first_tick,
                                  .link = {.limit = window},
                                  .clocks = window}}}),
            "The owner rejected the first DMA selection");
    const auto result = owner.finish();
    require(result.dma_events == 2 && result.elapsed == prefix_clocks &&
                core.state().registers.pc == iop_pc && !owner.application().instruction_pending(),
            "Native resumption must stop before the mapped I/O instruction");
    require(lane.read_transmit_word() == first_word,
            "The same-time TX refill missed the preceding native store");
  }

  static void verify_native_selection(bool refill) {
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto image = prepare(vm, words, iop_pc, dai_pin, true);
    bind_owner(vm, 0, image, words);
    couple(vm);
    auto &owner = vm.dsp_devices_.front();
    owner.startup().application_transport_ = 0;
    owner.startup().sport_installed_ = true;
    auto &io = owner.application();
    auto &lane = io.sports_.front().dma(SharcSportChannel::a);
    lane.write({.address = 0, .size = 4}, ram);
    lane.write({.address = 4, .size = 4}, 1);
    lane.write({.address = 8, .size = 4}, 2);
    lane.configure({.enabled = true, .transmit = true});

    constexpr unsigned limit = 6;
    constexpr unsigned clocks = 8;
    SharcWordExchange exchange;
    exchange.reset();
    exchange.append({.launch = 0, .complete = limit, .host = 0}, clocks);
    exchange.close(1);
    const DspCadence cadence(SharcClockRatio{.numerator = 2});
    SharcExecution::Work work{.owner = owner,
                              .interval = {.core = cores.front(),
                                           .transport = 0,
                                           .clocks = 1,
                                           .dma = {{.cadence = cadence,
                                                    .cursor = first_tick,
                                                    .start = first_tick,
                                                    .link = {.limit = limit},
                                                    .clocks = clocks,
                                                    .exchange = &exchange}}},
                              .admitted = clocks};
    SharcExecution::PendingDma pending = SharcApplicationIo::LocalEvent{.offset = 0};
    std::uint64_t deadline = 1;
    SharcExecution::NativeDmaContext context{
        .work = work, .pending = pending, .deadline = deadline};
    const auto deliver = [&](unsigned due) {
      return SharcExecution::deliver_native_dma(&context, {.deadline = due, .settled = due});
    };
    constexpr std::uint32_t idp0_event = 1U << 10;
    constexpr std::uint32_t dai_route = 12U << 10;
    io.dai_interrupt_.write({.address = 4, .size = 4}, idp0_event);
    io.picr_.write({.address = 0, .size = 4}, dai_route);
    io.dai_interrupt_.complete_idp_dma(1);
    require(deliver(1) == 0 && pending && work.progress.dma_events == 0,
            "An unlatched interrupt must stop before selection");
    context.latched.dai = true;
    if (refill) {
      owner.memory().write({.address = ram}, dma_word);
      const auto next =
          SharcExecution::deliver_native_dma(&context, {.deadline = 1, .settled = prefix_clocks});
      require(next == limit + 1 && deadline == next && lane.read_transmit_word() == dma_word &&
                  work.progress.dma_events == 2,
              "A refill must settle selection and the due word before the next issue");
    } else {
      require(deliver(1) == prefix_clocks && pending && pending->offset == 2 &&
                  !lane.snapshot().transmit_buffer,
              "A masked level must allow selection without reading SRAM");
      owner.memory().write({.address = ram}, dma_word);
      require(deliver(prefix_clocks) == limit + 1 && lane.read_transmit_word() == dma_word &&
                  work.progress.dma_events == 2,
              "The selected grant read ahead of its issue clock");
    }
    require(deliver(limit + 1) == 0 && pending && pending->offset == limit &&
                work.progress.dma_events == 2 && work.progress.completions == 0,
            "A closed peer must leave the same completion outstanding");
  }

  static void verify_dma_read_window() {
    McuStartupIo vm(PllResetCause::power_on);
    couple(vm);
    auto &io = vm.dsp_devices_.front().application();
    constexpr std::uint32_t idp_index = 0x2400;
    constexpr std::uint32_t stereo_chain = 0x443;
    constexpr std::array accesses{
        sharc::AbsoluteDataAccess{.pc = entry, .address = idp_index},
        sharc::AbsoluteDataAccess{.pc = entry + 1, .address = idp_index, .write = true},
        sharc::AbsoluteDataAccess{.pc = entry + 2, .address = dai_pin},
        sharc::AbsoluteDataAccess{.pc = entry + 3, .address = stereo_chain},
        sharc::AbsoluteDataAccess{.pc = entry + 4, .address = stereo_chain, .write = true}};
    io.bind_accesses(accesses);
    const auto saved = io.accesses_;
    constexpr std::array replacement{
        sharc::AbsoluteDataAccess{.pc = entry, .address = idp_index, .write = true}};
    io.bind_accesses(replacement);
    require(!io.local_dma_read(entry) && !io.timed_instruction(entry + 3),
            "A replacement image retained another section's DMA reads");
    io.bind_timed_accesses(saved);
    require(io.local_dma_read(entry) && !io.local_dma_read(entry + 1) &&
                !io.local_dma_read(entry + 2) && io.local_dma_read(entry + 3) &&
                !io.local_dma_read(entry + 4),
            "Only DMA parameter reads may use the private read interval");
    require(io.before_instruction(entry) == SharcApplicationIo::Cycle::waiting &&
                io.local_dma_read(entry) && !io.local_dma_read(entry + 1),
            "A pending IDP read lost its issuing instruction");
    constexpr unsigned int remaining = 7;
    require(io.advance_dma_read(prefix_clocks) == prefix_clocks && io.local_dma_read(entry),
            "IDP read crossed the private execution boundary");
    require(io.advance_dma_read(remaining) == remaining - prefix_clocks &&
                !io.read_pending_delivery(entry) && io.iop_.ready(),
            "IDP read did not stop at the response deadline");
  }

  static void verify_interrupt_during_dma_read() {
    constexpr std::uint32_t stereo_chain = 0x443;
    constexpr std::array code{nop, read_absolute | stereo_chain, nop};
    constexpr std::uint32_t read_pc = entry + 1;
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto native = prepare(vm, code, read_pc, stereo_chain);
    bind_owner(vm, 0, native, code);
    couple(vm);
    auto &core = cores.front();
    auto &owner = vm.dsp_devices_.front();
    auto &io = owner.application();
    constexpr std::uint8_t source = 13;
    constexpr std::uint32_t interrupt_enable = 1U << 12;
    constexpr std::uint32_t idp0_event = 1U << 10;
    constexpr std::uint32_t dai_route = 12U << 10;
    auto registers = core.registers();
    registers.mode1 |= interrupt_enable;
    registers.imask |= 1U << source;
    core.set_registers(registers);
    io.dai_interrupt_.write({.address = 4, .size = 4}, idp0_event);
    io.picr_.write({.address = 0, .size = 4}, dai_route);
    require(io.before_instruction(read_pc) == SharcApplicationIo::Cycle::waiting,
            "The stereo chain read did not issue");
    io.dai_interrupt_.complete_idp_dma(1);
    require(!core.interrupt_latched(source) &&
                owner.start({.core = core, .transport = 0, .clocks = prefix_clocks}),
            "A new interrupt forced publication during a private read");
    require(owner.finish().elapsed == prefix_clocks && core.interrupt_latched(source) &&
                core.registers().pc == read_pc && io.read_pending_delivery(read_pc),
            "The owner must latch the request and defer entry through the held read");
  }

  static void verify_arm_word_limit() {
    McuStartupIo vm(PllResetCause::power_on);
    couple(vm);
    constexpr SharcClockRatio cadence{.numerator = 2};
    vm.serial_cadence_.emplace(cadence);
    vm.word_serial_cursor_ = first_tick;
    auto &serial = vm.dsp_devices_.front().application();
    auto &frame = serial.paired_tdm_frame_.emplace();
    constexpr unsigned launch = 12;
    constexpr unsigned completion = 40;
    frame.boundaries.front() = {
        .transmit_start = launch, .receive_start = launch, .complete = completion};
    constexpr auto first_launch = first_tick + (2ULL * launch);
    require(vm.arm_link_publication() == first_launch && vm.arm_link_publication() == first_launch,
            "Two ARM grants must share the pending launch time");
    vm.mcasp_service_due_ = true;
    require(vm.arm_link_publication() == first_tick,
            "Pending FIFO service must precede a projected link deadline");
    vm.mcasp_service_due_ = false;
    frame.clock = launch + 1;
    *vm.word_serial_cursor_ += 2ULL * frame.clock;
    require(vm.arm_link_publication() == first_tick + (2ULL * completion),
            "Moving the cursor past launch must expose completion");
    vm.project_link();
    require(!vm.arm_word_limit_, "Rescheduling the link must discard its old projection");
    serial.paired_tdm_frame_.reset();
    require(!vm.arm_link_publication(), "An unsettled route has no reusable publication");
  }

  static void verify_serial_order() {
    McuStartupIo vm(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    vm.bind_dsps(cores);
    const auto native = prepare(vm, words, iop_pc);
    bind(vm, native, words);
    couple(vm);
    // Both stores are the third private issue, at 104 and 105 respectively.
    constexpr auto publication = first_tick + 4;
    vm.link_deadline_ = publication;
    require(vm.run_sharc_owners(publication, true) && !vm.sharc_owners_running(),
            "The serial observer must join both owners at its publication");
    require(vm.scheduler_.pending().empty() && vm.link_deadline_ == publication &&
                vm.dsp_issue_[0] == io_deadline && vm.dsp_issue_[1] == publication + 1,
            "A serial publication moved the native issue boundary");
    require(vm.dsp_devices_.front().memory().read({.address = ram + 1}) == first_word &&
                vm.dsp_devices_.back().memory().read({.address = ram + 1}) == 0,
            "DMA must observe the simultaneous store and exclude the later peer store");
  }

  static void verify_release_during_native_admission() {
    constexpr auto poll = entry + 1;
    constexpr std::uint64_t test_pin = 0x148500000001;
    constexpr std::uint64_t repeat = 0x063a00000000 | poll;
    constexpr std::array code{nop, test_pin, repeat, nop, nop};
    const auto image =
        sharc::Core::compile(program(code), {.callbacks = {}, .owner_io_boundaries = true});
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    bind_owner(board, 0, image, code);
    couple(board);
    auto &owner = board.dsp_devices_.front();
    auto &core = cores.front();
    const auto saved = core.save();
    constexpr auto branch_issue = 2U;
    const auto before = core.state().progress;
    for (const bool released : {false, true}) {
      core.restore(saved);
      require(
          owner.start({.core = core, .transport = 0, .clocks = branch_issue, .release = released}),
          "A release sample must fit into a native interval at its issue time");
      const auto progress = owner.finish();
      require(progress.elapsed > 0 &&
                  core.state().progress.instructions == before.instructions + 2 &&
                  core.registers().pc == (released ? poll + 2 : poll),
              "The native branch must use the FLAG0 sample supplied for its original issue");
    }
  }
};

} // namespace lead_a1

int main() try {
  lead_a1::SharcOwnerFixture::verify_buffered_limit();
  lead_a1::SharcOwnerFixture::verify_shaper_write_guard();
  lead_a1::SharcOwnerFixture::verify_boot_peripheral_spans();
  lead_a1::SharcOwnerFixture::verify_boot_flag_poll();
  lead_a1::SharcOwnerFixture::verify_wait_boundaries();
  lead_a1::SharcOwnerFixture::verify_sram_paths();
  lead_a1::SharcOwnerFixture::verify_local_control_resume();
  lead_a1::SharcOwnerFixture::verify_masked_interrupt_window();
  lead_a1::SharcOwnerFixture::verify_sampled_requests_during_owner_window();
  lead_a1::SharcOwnerFixture::verify_installed_wait();
  lead_a1::SharcOwnerFixture::verify_command_receivers();
  lead_a1::SharcOwnerFixture::verify_selected_receiver();
  lead_a1::SharcOwnerFixture::verify_owner_publication();
  lead_a1::SharcOwnerFixture::verify_dma_status_delivery();
  lead_a1::SharcOwnerFixture::verify_private_refill_before_io(false);
  lead_a1::SharcOwnerFixture::verify_private_refill_before_io(true);
  lead_a1::SharcOwnerFixture::verify_native_selection(false);
  lead_a1::SharcOwnerFixture::verify_native_selection(true);
  lead_a1::SharcOwnerFixture::verify_dma_read_window();
  lead_a1::SharcOwnerFixture::verify_interrupt_during_dma_read();
  lead_a1::SharcOwnerFixture::verify_arm_word_limit();
  lead_a1::SharcOwnerFixture::verify_serial_order();
  lead_a1::SharcOwnerFixture::verify_release_during_native_admission();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
