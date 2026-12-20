// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/audio_clock.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/scheduler.hpp"
#include "vi/dsp/board/sharc_application_io.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_clock.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/sharc_startup.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <optional>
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
constexpr unsigned int first_dsp_event = 7;
constexpr unsigned int peer_dsp_event = 8;
constexpr unsigned int serial_event = 9;
constexpr unsigned int midi_event = 12;
constexpr unsigned int timer_match_event = 1;
constexpr std::uint64_t first_auxclk = 104;
constexpr std::uint64_t auxclk_period = 19;
constexpr std::uint64_t first_tick = 100;
constexpr std::uint64_t peer_tick = 101;
constexpr std::uint64_t io_deadline = 106;
constexpr std::uint64_t proposed_deadline = 110;
constexpr unsigned int prefix_clocks = 3;
constexpr std::uint32_t iop_pc = entry + 4;
constexpr std::array words{nop, load_indexed, nop, store_indexed | 1, read_absolute | dai_pin, nop};
constexpr std::uint32_t variable_iop_pc = entry + 5;
constexpr std::uint64_t jump_absolute = 0x063e00000000;
constexpr std::array variable_words{
    nop, nop, nop, jump_absolute | variable_iop_pc, nop, read_absolute | dai_pin, nop};
constexpr std::array refill_words{nop,
                                  load_indexed,
                                  store_indexed | 1,
                                  jump_absolute | variable_iop_pc,
                                  nop,
                                  read_absolute | dai_pin,
                                  nop};
constexpr std::uint32_t jump_clocks = 4;
constexpr std::uint64_t jump_board_clocks = std::uint64_t{jump_clocks} * 2;
constexpr std::uint64_t grouped_instructions = 3;
constexpr std::uint64_t grouped_clocks = (grouped_instructions - 1) + jump_clocks;
constexpr std::uint64_t grouped_boundary = first_tick + (grouped_clocks * 2);
constexpr std::uint64_t refill_boundary = 108;
constexpr unsigned int long_prefix_clocks = 24;
constexpr auto longer_words = [] {
  std::array<std::uint64_t, long_prefix_clocks + 3> code{};
  for (unsigned int index = 1; index <= long_prefix_clocks; index += 2) {
    code[index] = load_indexed;
    code[index + 1] = store_indexed | 1;
  }
  code[long_prefix_clocks + 1] = read_absolute | dai_pin;
  return code;
}();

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

struct PairedRamGrantFixture {
  static void verify_shaper_write_guard() {
    constexpr std::uint32_t shaper_first = 0x1c126f;
    constexpr std::uint32_t shaper_last = 0x1c2767;
    constexpr std::uint32_t unprepared = 0x1c3000;
    constexpr std::uint16_t before = 0x1234;
    constexpr std::uint16_t after = 0x5678;
    constexpr std::array protected_accesses{
        SharcAccess{.address = shaper_first, .width = SharcWidth::short16},
        SharcAccess{.address = shaper_last, .width = SharcWidth::short16},
        SharcAccess{.address = 0xe0938, .width = SharcWidth::normal32},
        SharcAccess{.address = 0xe0625, .width = SharcWidth::wide48}};
    constexpr SharcAccess outside{.address = unprepared, .width = SharcWidth::short16};
    McuStartupIo board(PllResetCause::power_on);
    for (unsigned int transport = 0; transport < board.dsp_devices_.size(); ++transport) {
      auto &dsp = board.dsp_devices_.at(transport);
      dsp.startup.stage_ = SharcStartup::Stage::application;
      dsp.startup.application_transport_ = transport;
      dsp.startup.sport_entry_ = entry;
      for (const auto target : protected_accesses) {
        dsp.memory.write(target, before);
        dsp.startup.device_fault_ = {};
        const auto space = target.width == SharcWidth::wide48 ? sharc::MemorySpace::program
                                                              : sharc::MemorySpace::data;
        require(!dsp.startup.write(space, target, after) && dsp.startup.device_fault_,
                "The SPORT shaper code was writable through a physical alias");
        try {
          std::rethrow_exception(dsp.startup.device_fault_);
        } catch (const std::runtime_error &error) {
          require(std::string_view(error.what()).ends_with("aliases prepared instructions"),
                  "The write failed for a reason other than prepared instruction protection");
        }
        require(dsp.memory.read(target) == before, "A rejected write changed the shaper backing");
      }
      require(dsp.startup.write(sharc::MemorySpace::data, outside, after) &&
                  dsp.memory.read(outside) == after,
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

  static void verify_native_sram() {
    constexpr std::array native_words{load_indexed, store_indexed | 1, load_indexed | 1, nop};
    constexpr unsigned raw_word_shift = 8;
    McuStartupIo board(PllResetCause::power_on);
    auto &dsp = board.dsp_devices_.front();
    auto &startup = dsp.startup;
    startup.stage_ = SharcStartup::Stage::application;
    dsp.memory.write({.address = ram}, first_word);
    dsp.memory.write({.address = ram + 1}, 0);
    startup.native_banks_ = dsp.memory.initialized_word_banks();
    require(startup.native_banks_.size() == 1 && startup.native_banks_.front().first == ram &&
                startup.native_banks_.front().words.size() == 2,
            "The native word bank includes SRAM with unknown bits");
    auto image = program(native_words);
    auto &layout = image.variants.front().layout;
    auto pm = layout.regions.back();
    pm.space = sharc::MemorySpace::program;
    layout.regions.push_back(pm);
    startup.add_application_sram(layout);
    require(layout.regions[1].storage_id == layout.regions[2].storage_id &&
                layout.regions[1].write_via_io && layout.regions[2].write_via_io,
            "PM and DM need the same physical bank with journaled writes");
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

    give_dma_input(dsp.memory);
    const auto initial = core.save();
    const auto run = [&] {
      const auto result =
          startup.run_application_window(core, {.transport = 0, .cycles = prefix_clocks});
      require(result.instructions == prefix_clocks && result.ram_packets == 1 &&
                  startup.native_banks_.front().words[1] == dma_word &&
                  core.registers().pe[0].data[0][0] == (std::uint64_t{dma_word} << raw_word_shift),
              "Native reads did not observe the DMA and the preceding journaled RAM store");
    };
    run();
    startup.abort_application_window();
    core.restore(initial);
    require(startup.native_banks_.front().words[1] == 0,
            "An aborted grant changed the native word bank");
    run();
    startup.commit_application_window();
    require(dsp.memory.read({.address = ram + 1}) == dma_word,
            "The committed store was not visible through the physical bank");
  }

  static void verify_wait_boundaries() {
    McuStartupIo board(PllResetCause::power_on);
    for (unsigned int transport = 0; transport < sport_vectors.size(); ++transport) {
      const auto vector = sport_vectors.at(transport);
      auto &startup = board.dsp_devices_.at(transport).startup;
      auto active = wait_program(vector);
      startup.application_boundaries(active, transport, visa_wait);
      require(active.variants.front().owner_boundaries == std::vector{vector},
              "The already-bound SPORT wait still requires scalar issue");

      auto rebind = wait_program(vector);
      rebind.variants.front().entries.insert(rebind.variants.front().entries.begin(), vector);
      startup.application_boundaries(rebind, transport, vector);
      require(rebind.variants.front().owner_boundaries == std::vector{vector, visa_wait},
              "The native grant could pass the entry that needs the board to rebind it");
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
    board.dsp_devices_.front().startup.application_boundaries(image, 0, visa_wait);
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
      const auto stepped = core.run(1);
      require(stepped.progress.instructions == 1 && stepped.progress.base_cycles == branch_period,
              "Ordinary VISA wait timing differs from the documented branch period");
    }
    require(core.state() == state, "Grouping the SPORT wait changed the DSP state");
  }

  static void couple(McuStartupIo &board) {
    constexpr SharcClockRatio dsp_cadence{.numerator = 2};
    constexpr SharcClockRatio source_cadence{.numerator = 8};
    for (auto &dsp : board.dsp_devices_) {
      dsp.startup.stage_ = SharcStartup::Stage::application;
      dsp.cadence.emplace(dsp_cadence);
      dsp.application.bind_source_clock(source_cadence);
      dsp.application.start_serial_dma(dsp.control, dsp.spi, dsp.ram_bus.state());
    }
    board.scheduler_.rearm(first_dsp_event, first_tick);
    board.scheduler_.rearm(peer_dsp_event, peer_tick);
  }

  static void queue_midi(McuStartupIo &board, std::uint64_t deadline) {
    constexpr std::uint64_t clocks = 5;
    constexpr std::array<std::uint8_t, 1> midi{0x90};
    board.queue_uart1_receive({.start = deadline - clocks, .cycles_per_byte = clocks}, midi);
  }

  struct TimerSetup {
    std::uint32_t period;
    std::uint64_t first_edge{first_auxclk};
  };

  static void start_timer(McuStartupIo &board, TimerSetup timer) {
    constexpr std::uint32_t timer_period = 0x01c2001c;
    constexpr std::uint32_t timer_control = 0x01c20020;
    constexpr std::uint32_t timer_global = 0x01c20024;
    constexpr std::uint32_t timer34_continuous = 1U << 23;
    constexpr std::uint32_t release_unchained_timer34 = 6;
    constexpr auto bytes = sizeof(std::uint32_t);
    const auto io = board.callbacks();
    require(io.write(io.owner, timer_global, bytes, release_unchained_timer34) &&
                io.write(io.owner, timer_period, bytes, timer.period) &&
                io.write(io.owner, timer_control, bytes, timer34_continuous),
            "The board could not start the Timer64P fixture");
    board.next_auxclk_ = timer.first_edge;
    board.schedule_timer_match();
  }

  static std::uint64_t timer_counter(McuStartupIo &board) {
    constexpr std::uint32_t tim34 = 0x14;
    return board.timer0_.read({.address = tim34, .size = sizeof(std::uint32_t)});
  }

  static void verify_timer_calendar() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    start_timer(board, {.period = 2});
    const auto match = first_auxclk + auxclk_period;
    const auto original = board.scheduler_.state();
    const auto planned = board.plan_sharc_application_pair(match + auxclk_period);
    if (!planned) { throw std::runtime_error("The timer compare blocked early DSP work"); }
    require(planned->before == match && timer_counter(board) == 0 &&
                board.scheduler_.state() == original,
            "The DSPs crossed the compare or took ownership of quiet timer time");

    for (auto &dsp : board.dsp_devices_) { dsp.memory.begin_ram_window(0); }
    const McuStartupIo::PendingSharcPair quiet{
        .window = *planned,
        .initial = {cores[0].save(), cores[1].save()},
        .progress = {{{.clocks = static_cast<std::uint32_t>(planned->advances[0].events)},
                      {.clocks = static_cast<std::uint32_t>(planned->advances[1].events)}}}};
    board.publish_sharc_pair(quiet);
    const auto next = board.scheduler_.claim();
    if (!next) { throw std::runtime_error("The paired grant lost the next timer event"); }
    require(next->event.source == timer_match_event && next->event.timestamp == match &&
                timer_counter(board) == 0 && board.periodic_dispatches().auxclk == 0,
            "DSP publication aged the timer or moved its tied match");
    board.dispatch(next->event);
    require(timer_counter(board) == 2 &&
                board.scheduler_.state().sources[timer_match_event].next ==
                    match + (3 * auxclk_period) &&
                board.periodic_dispatches().auxclk == 0 && !board.fault(),
            "Timer64P did not publish its two compare deadlines without periodic dispatch");
  }

  static void verify_held_read_deadline(bool tied) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    cores.front().reset(entry);
    couple(board);
    board.scheduler_.park(peer_dsp_event);
    auto &device = board.dsp_devices_.front();
    device.worker.reset();
    constexpr std::array accesses{sharc::AbsoluteDataAccess{.pc = entry, .address = dai_pin}};
    device.application.bind_accesses(accesses);
    require(device.application.before_instruction(entry) == SharcApplicationIo::Cycle::waiting,
            "The IOP fixture did not hold the authored read");
    constexpr std::uint32_t quiet_read_clocks = 6;
    constexpr std::uint64_t clock_stride = 2;
    constexpr auto response_at = first_tick + (quiet_read_clocks * clock_stride);
    constexpr auto word_deadline = response_at + clock_stride;
    if (tied) {
      queue_midi(board, first_tick);
    } else {
      board.scheduler_.rearm(serial_event, word_deadline);
      board.word_serial_cursor_ = first_tick;
      board.serial_cadence_.emplace(SharcClockRatio{.numerator = clock_stride});
    }
    const auto initial = cores.front().state();
    const auto schedule = board.scheduler_.state();
    const auto before = tied ? first_tick : response_at;
    require(board.next_arm_event_cycle() == before && board.scheduler_.state() == schedule,
            "Predicting the IOP wait changed its state or crossed a peer deadline");
    if (!tied) {
      const auto next = board.scheduler_.next();
      if (!next) { throw std::runtime_error("The IOP wait lost its first reservation"); }
      require(board.advance_held_sharc_read(*next, before),
              "The held read could not advance to its response deadline");
    }
    board.arm_boundary(tied ? first_tick : response_at - 1);
    const auto &published = board.scheduler_.state().sources;
    const auto clocks = tied ? 1U : quiet_read_clocks;
    require(!board.fault() && cores.front().state() == initial &&
                published[first_dsp_event].sequence == clocks &&
                published[first_dsp_event].next == first_tick + (clock_stride * clocks) &&
                board.periodic_dispatches().sharc == static_cast<unsigned int>(tied),
            "An IOP wait ran the core or retired at the wrong board clock");
    require(device.application.quiet_application_clocks(quiet_read_clocks) ==
                quiet_read_clocks - clocks,
            "The IOP bridge did not age exactly through the published wait");
    if (!tied) {
      require(published[serial_event].next == word_deadline &&
                  board.word_serial_cursor_ == first_tick,
              "An IOP wait changed the independent serial projection");
      require(board.next_arm_event_cycle() == response_at,
              "ARM received a grant past the IOP response");
      require(device.startup.advance_held_read(cores.front(), 0) ==
                      SharcStartup::ReadDelivery::ready &&
                  cores.front().state() == initial &&
                  device.application.before_instruction(entry) ==
                      SharcApplicationIo::Cycle::instruction,
              "The caller did not deliver the read response independently of the SHARC core");
    }
  }

  static void verify_variable_calendar(bool fractional) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    if (fractional) {
      constexpr SharcClockRatio cadence{.numerator = 5, .denominator = 2};
      board.dsp_devices_[0].cadence.emplace(cadence);
      auto &peer = board.dsp_devices_[1].cadence.emplace(cadence);
      require(peer.advance(1) == 2, "The variable-cycle fixture lost the peer clock phase");
    }
    constexpr std::uint32_t fractional_clocks = 5;
    constexpr std::uint64_t fractional_interval = 12;
    const auto clocks = fractional ? fractional_clocks : jump_clocks;
    const auto boundary = first_tick + (fractional ? fractional_interval : jump_board_clocks);
    const auto calendar = board.plan_sharc_application_pair(boundary);
    if (!calendar) { throw std::runtime_error("The variable-cycle fixture did not open a grant"); }
    McuStartupIo::PendingSharcPair pair{
        .window = *calendar,
        .initial = {cores[0].save(), cores[1].save()},
        .progress = {{{.clocks = clocks, .instructions = 1, .last_issue = 0},
                      {.clocks = clocks, .instructions = 2, .last_issue = 1}}}};
    require(board.sharc_pair_cut(pair) == boundary,
            "Retirement counts shortened a grant which filled the clock budget");
    board.stamp_sharc_pair(pair);
    const auto &first = pair.window.advances[0];
    const auto &peer = pair.window.advances[1];
    const auto peer_last = peer_tick + (fractional ? 3 : 2);
    const auto peer_next = boundary + (fractional ? 2 : 1);
    require(first.events == 1 && first.last == first_tick && first.next == boundary &&
                peer.events == 2 && peer.last == peer_last && peer.next == peer_next,
            "The variable-cycle grant moved one of the owner's issue timestamps");
    auto &cadences = pair.window.cadences;
    require(cadences[0].advance(1) == (fractional ? 3 : 2) && cadences[1].advance(1) == 2,
            "The paired grant did not retain each independent clock phase");
  }

  static void verify_refill_calendar() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    const auto plan = board.plan_sharc_application_pair(refill_boundary);
    if (!plan) { throw std::runtime_error("The refill fixture did not open a calendar grant"); }
    constexpr std::uint32_t issue = 2;
    constexpr std::uint32_t retired = 3;
    constexpr std::uint32_t clocks = 6;
    require(plan->advances[0].events == 4 && plan->advances[1].events == 4,
            "The authored boundary must leave two refill clocks after the grant");
    McuStartupIo::PendingSharcPair pair{
        .window = *plan,
        .initial = {cores[0].save(), cores[1].save()},
        .progress = {{{.clocks = clocks, .instructions = retired, .last_issue = issue},
                      {.clocks = clocks, .instructions = retired, .last_issue = issue}}}};
    require(board.sharc_pair_cut(pair) == refill_boundary, "A refill changed the serial cutoff");
    board.stamp_sharc_pair(pair);
    const auto &first = pair.window.advances[0];
    const auto &peer = pair.window.advances[1];
    constexpr std::uint64_t first_issue = 104;
    constexpr std::uint64_t peer_issue = 105;
    constexpr std::uint64_t first_next = 112;
    constexpr std::uint64_t peer_next = 113;
    require(first.events == retired && first.last == first_issue && first.next == first_next &&
                peer.events == retired && peer.last == peer_issue && peer.next == peer_next,
            "A refill shifted the next DSP issue");
  }

  static void verify_dma_mode_fence(McuStartupIo &board, const BoardScheduleState &calendar) {
    auto &peer = board.dsp_devices_[1];
    constexpr std::uint32_t rotating_dma_priority = 0x80;
    const auto previous = peer.control.snapshot().control;
    peer.memory.begin_instruction();
    peer.memory.write({.address = sharc_sysctl_word}, previous | rotating_dma_priority);
    peer.memory.commit_instruction();
    require(peer.control.snapshot().delayed &&
                !board.plan_sharc_application_pair(proposed_deadline),
            "The paired calendar crossed a pending SYSCTL effect on peer DMA arbitration");

    peer.control.advance_internal_clocks(1);
    const auto control = peer.control.snapshot();
    require(!control.delayed && control.dma_rotation == false &&
                control.dma_commands.back() == true &&
                !board.plan_sharc_application_pair(proposed_deadline),
            "The paired calendar crossed the delayed half-PCLK DMA priority command");
    require(board.scheduler_.state() == calendar,
            "Refusing the pending DMA command changed the board calendar");
  }

  static void verify_calendar(bool fractional) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    if (fractional) {
      constexpr SharcClockRatio cadence{.numerator = 5, .denominator = 2};
      board.dsp_devices_[0].cadence.emplace(cadence);
      auto &peer = board.dsp_devices_[1].cadence.emplace(cadence);
      require(peer.advance(1) == 2, "The authored peer clock lost its fractional phase");
    }
    const auto midi_deadline = fractional ? io_deadline + 1 : io_deadline;
    queue_midi(board, midi_deadline);

    // An updated FLAG1 at the peer cannot be passed until its GPIO input is visible to ARM.
    constexpr std::uint32_t flag1_direction = 1U << 3;
    constexpr std::uint32_t flag1_level = 1U << 2;
    auto registers = cores[1].registers();
    registers.flags = flag1_direction;
    registers.flag_latches = flag1_level;
    cores[1].set_registers(registers);
    require(!board.plan_sharc_application_pair(proposed_deadline),
            "An unpublished peer FLAG1 was admitted into a paired grant");
    board.publish_sharc_ready(1, true);

    const auto original = board.scheduler_.state();
    const auto plan = board.plan_sharc_application_pair(proposed_deadline);
    if (!plan) { throw std::runtime_error("The published FLAG1 did not release the calendar"); }
    require(plan->before == midi_deadline, "The paired calendar crossed the exact UART cutoff");
    constexpr std::array sources{first_dsp_event, peer_dsp_event};
    constexpr std::array<std::uint64_t, 2> integral_last{104, 105};
    constexpr std::array<std::uint64_t, 2> integral_next{106, 107};
    constexpr std::array<std::uint64_t, 2> fractional_last{105, 106};
    constexpr std::array<std::uint64_t, 2> fractional_next{107, 109};
    const auto &last = fractional ? fractional_last : integral_last;
    const auto &next = fractional ? fractional_next : integral_next;
    for (std::size_t index = 0; index < sources.size(); ++index) {
      const auto &advance = plan->advances[index];
      require(advance.source == sources[index] && advance.events == prefix_clocks &&
                  advance.last == last[index] && advance.next == next[index],
              "A paired owner advanced at the wrong board clock");
    }
    require(board.scheduler_.state() == original &&
                original.sources[midi_event].next == midi_deadline,
            "The preflight retired an event or advanced the UART boundary");
    verify_dma_mode_fence(board, original);
  }

  static void verify_timed_entry() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    constexpr std::uint64_t store_absolute = 0x110000000000;
    constexpr std::array image_words{
        read_absolute | ram, read_absolute | dai_pin, store_absolute | dai_pin, nop};
    const auto accesses = sharc::Core::absolute_data_accesses(program(image_words));
    const std::array expected{
        sharc::AbsoluteDataAccess{.pc = entry, .address = ram},
        sharc::AbsoluteDataAccess{.pc = entry + 1, .address = dai_pin},
        sharc::AbsoluteDataAccess{.pc = entry + 2, .address = dai_pin, .write = true}};
    require(std::ranges::equal(accesses, expected), "The entry fixture lost its IOP operands");
    for (auto &dsp : board.dsp_devices_) { dsp.application.bind_accesses(accesses); }
    const auto calendar = board.scheduler_.state();

    const auto quiet = board.plan_sharc_application_pair(proposed_deadline);
    require(quiet && quiet->before == proposed_deadline,
            "An absolute RAM operand incorrectly fenced the paired grant");
    for (auto &core : cores) {
      for (const auto pc : {entry + 1, entry + 2}) {
        core.reset(pc);
        require(!board.plan_sharc_application_pair(proposed_deadline),
                "An IOP instruction at the entry sent a futile paired grant to the workers");
      }
      core.reset(entry);
    }
    const auto resumed = board.plan_sharc_application_pair(proposed_deadline);
    require(resumed && resumed->before == proposed_deadline &&
                board.scheduler_.state() == calendar &&
                std::ranges::none_of(
                    board.dsp_devices_,
                    [](const auto &dsp) { return dsp.application.instruction_pending(); }),
            "IOP preflight consumed a device operation or changed board time");
  }

  static void verify_grant_reaches_published_deadline() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);

    constexpr std::uint64_t native_clocks = 768;
    constexpr auto deadline = first_tick + (native_clocks * 2);
    queue_midi(board, deadline);
    const auto calendar = board.scheduler_.state();
    const auto window = board.plan_sharc_application_pair(deadline + 1);
    require(window && window->before == deadline && window->advances[0].events == native_clocks &&
                window->advances[1].events == native_clocks && board.scheduler_.state() == calendar,
            "The SHARC owners did not reach the next published peer deadline");
  }

  static sharc::NativeImage prepare(McuStartupIo &board,
                                    std::span<const std::uint64_t> instructions,
                                    std::uint32_t owner_pc) {
    auto image = program(instructions);
    board.dsp_devices_.front().application.add_layout(image.variants.front().layout, 1);
    const sharc::AbsoluteDataAccess access{.pc = owner_pc, .address = dai_pin};
    const auto operands = sharc::Core::absolute_data_accesses(image);
    require(operands.size() == 1 && operands.front() == access,
            "The static absolute operand scan included an indexed RAM access");
    board.dsp_devices_.front().startup.application_boundaries(image, 0, {});
    require(std::ranges::contains(image.variants.front().owner_boundaries, owner_pc),
            "The posted device access has no prepared owner cut");
    return sharc::Core::compile(image, {.callbacks = {}, .owner_io_boundaries = true});
  }

  static void bind_owner(McuStartupIo &board,
                         std::size_t owner,
                         const sharc::NativeImage &native,
                         std::span<const std::uint64_t> instructions) {
    constexpr std::array input{first_word, peer_word};
    auto &dsp = board.dsp_devices_[owner];
    auto &core = board.dsps_->at(owner);
    auto &startup = dsp.startup;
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
    dsp.memory.write({.address = ram}, input[owner]);
    dsp.memory.write({.address = ram + 1}, 0);
    dsp.cadence.emplace(SharcClockRatio{.numerator = 2});
    dsp.application.bind_accesses(native.absolute_data_accesses());
    require(core.run(1).progress.instructions == 1 && core.registers().pc == entry + 1,
            "The authored entry NOP did not reach the application continuation");
  }

  static void bind(McuStartupIo &board,
                   const sharc::NativeImage &native,
                   std::span<const std::uint64_t> instructions) {
    for (std::size_t owner = 0; owner < board.dsp_devices_.size(); ++owner) {
      bind_owner(board, owner, native, instructions);
    }
  }

  static McuStartupIo::SharcPairWindow plan(std::uint64_t events) {
    const auto limit = events * 2;
    const DspCadence cadence({.numerator = 2});
    return {.before = first_tick + limit,
            .advances = {{
                {.source = first_dsp_event,
                 .events = events,
                 .last = first_tick + limit - 2,
                 .next = first_tick + limit},
                {.source = peer_dsp_event,
                 .events = events,
                 .last = peer_tick + limit - 2,
                 .next = peer_tick + limit},
            }},
            .cadences = {cadence, cadence}};
  }

  static void verify() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, words, iop_pc);
    bind(board, native, words);
    auto &first = board.dsp_devices_.front();
    auto &peer = board.dsp_devices_.back();
    board.scheduler_.rearm(first_dsp_event, first_tick);
    board.scheduler_.rearm(peer_dsp_event, peer_tick);
    const auto calendar = board.scheduler_.state();

    constexpr unsigned int proposed_clocks = 5;
    auto trial = board.snapshot_sharc_pair(plan(proposed_clocks));
    board.execute_application_grants(trial, {true, true});
    require(board.sharc_pair_cut(trial) == io_deadline &&
                trial.progress[0].clocks == prefix_clocks &&
                trial.progress[1].clocks == prefix_clocks && trial.progress[0].ram_packets == 2 &&
                trial.progress[1].ram_packets == 2 && cores[0].registers().pc == iop_pc &&
                cores[1].registers().pc == iop_pc,
            "The real startup RAM callback or common clock cut missed the posted IOP instruction");
    require(first.memory.read({.address = ram + 1}) == first_word &&
                peer.memory.read({.address = ram + 1}) == peer_word &&
                !first.application.instruction_pending() && !peer.application.instruction_pending(),
            "A speculative IOP request retired or both RAM owners wrote the same word");
    board.pending_sharc_pair_ = std::move(trial);
    constexpr std::uint64_t early_arm_observer = 103;
    board.settle_sharc_pair(early_arm_observer);
    require(board.scheduler_.state() == calendar && cores[0].registers().pc == entry + 1 &&
                cores[1].registers().pc == entry + 1 &&
                first.memory.read({.address = ram + 1}) == 0 &&
                peer.memory.read({.address = ram + 1}) == 0,
            "An early ARM observer did not restore both RAM owners and their PC positions");

    give_dma_input(first.memory);
    auto admitted = board.snapshot_sharc_pair(plan(prefix_clocks));
    board.execute_application_grants(admitted, {true, true});
    require(admitted.progress[0].clocks == prefix_clocks &&
                admitted.progress[1].clocks == prefix_clocks,
            "The owner could not replay the exact shortened native prefix");
    first.startup.commit_application_window();
    peer.startup.commit_application_window();
    require(first.memory.read({.address = ram + 1}) == dma_word &&
                peer.memory.read({.address = ram + 1}) == peer_word,
            "The replay did not retain the independently clocked DMA replacement");
  }

  static void verify_retained_native_prefix(bool peer_refill) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto peer_iop_pc = peer_refill ? variable_iop_pc : entry + long_prefix_clocks + 1;
    const auto peer_words = peer_refill ? std::span<const std::uint64_t>{refill_words}
                                        : std::span<const std::uint64_t>{longer_words};
    const auto first_native = prepare(board, words, iop_pc);
    const auto peer_native = prepare(board, peer_words, peer_iop_pc);
    bind_owner(board, 0, first_native, words);
    bind_owner(board, 1, peer_native, peer_words);
    couple(board);
    auto &[first, peer] = board.dsp_devices_;
    const auto calendar = board.scheduler_.state();
    const std::array initial{cores[0].state(), cores[1].state()};

    const auto proposed = board.plan_sharc_application_pair(proposed_deadline);
    if (!proposed) {
      throw std::runtime_error("The asymmetric native fixture did not open a grant");
    }
    auto pair = board.snapshot_sharc_pair(*proposed);
    board.execute_application_grants(pair, {true, true});
    require(pair.progress[0].clocks == prefix_clocks && pair.progress[1].clocks > prefix_clocks &&
                board.sharc_pair_cut(pair) == io_deadline,
            "The first SHARC did not establish the earlier IOP deadline");
    const auto retained = cores[0].state();
    const auto retained_peer = peer_refill ? cores[1].state() : initial[1];
    const auto peer_value = peer_refill ? peer_word : 0U;
    if (peer_refill) {
      require(pair.progress[1].clocks == grouped_clocks &&
                  pair.progress[1].last_issue == grouped_instructions - 1,
              "The peer's final issue did not start before the cut and complete afterwards");
    }
    const auto retry = board.prepare_sharc_pair_retry(pair, io_deadline);
    if (!retry) { throw std::runtime_error("The earlier IOP deadline did not admit a retry"); }
    require(*retry == std::array{false, !peer_refill} && cores[0].state() == retained &&
                cores[1].state() == retained_peer &&
                first.memory.read({.address = ram + 1}) == first_word &&
                peer.memory.read({.address = ram + 1}) == peer_value &&
                board.scheduler_.state() == calendar,
            "The shorter window did not preserve the retirement prefix of each owner");

    board.execute_application_grants(pair, *retry);
    require(cores[0].state() == retained && peer.memory.read({.address = ram + 1}) == peer_word &&
                board.sharc_pair_cut(pair) == io_deadline,
            "The peer did not reach the earlier deadline independently");
    board.stamp_sharc_pair(pair);
    board.abort_sharc_pair(pair);
    require(cores[0].state() == initial[0] && cores[1].state() == initial[1] &&
                first.memory.read({.address = ram + 1}) == 0 &&
                peer.memory.read({.address = ram + 1}) == 0 && board.scheduler_.state() == calendar,
            "An early ARM observer could not roll back the retained and replayed prefixes");

    const auto repeat = board.speculate_sharc_pair(proposed_deadline);
    if (!repeat) {
      throw std::runtime_error("The normal paired scheduler did not admit the retry");
    }
    require(repeat->window.before == io_deadline,
            "The normal paired scheduler did not shorten the asymmetric window");
    board.publish_sharc_pair(*repeat);
    const auto peer_resume = peer_tick + ((peer_refill ? grouped_clocks : prefix_clocks) * 2U);
    require(first.memory.read({.address = ram + 1}) == first_word &&
                peer.memory.read({.address = ram + 1}) == peer_word &&
                board.next_event_cycle() == io_deadline &&
                board.scheduler_.state().sources[peer_dsp_event].next == peer_resume,
            "The reused prefix changed RAM publication or the peer resume deadline");
  }

  static void verify_one_issue_before_peer_effect() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    constexpr std::array short_code{nop, nop, read_absolute | dai_pin, nop};
    constexpr auto first_iop = entry + 2;
    constexpr auto peer_iop = entry + long_prefix_clocks + 1;
    const auto first_native = prepare(board, short_code, first_iop);
    const auto peer_native = prepare(board, longer_words, peer_iop);
    bind_owner(board, 0, first_native, short_code);
    bind_owner(board, 1, peer_native, longer_words);
    couple(board);

    constexpr auto cut = first_tick + 2;
    const auto grant = board.speculate_sharc_pair(proposed_deadline);
    if (!grant) { throw std::runtime_error("The scheduler rejected the shortened native window"); }
    require(grant->window.before == cut && grant->window.advances[0].events == 1 &&
                grant->window.advances[1].events == 1 && grant->progress[0].instructions == 1 &&
                grant->progress[1].instructions == 1,
            "The second owner did not retire its one private instruction before the IOP event");
    board.publish_sharc_pair(*grant);
    const auto &published = board.scheduler_.state().sources;
    require(published[first_dsp_event].next == cut && published[peer_dsp_event].next == cut + 1 &&
                cores.front().state().registers.pc == first_iop &&
                board.dsp_devices_.back().memory.read({.address = ram + 1}) == 0,
            "The shorter window moved the IOP deadline or retained a later SRAM store");
  }

  static void verify_held_read_publication() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    constexpr auto read_pc = entry + long_prefix_clocks + 1;
    const auto native = prepare(board, longer_words, read_pc);
    bind(board, native, longer_words);
    couple(board);
    auto &[first, peer] = board.dsp_devices_;
    const auto prefix = first.startup.run_application_window(
        cores[0], {.transport = 0, .cycles = long_prefix_clocks});
    require(prefix.instructions == long_prefix_clocks && cores[0].registers().pc == read_pc,
            "The native prefix did not save its continuation at the IOP read");
    first.startup.commit_application_window();
    first.startup.age_application_foreground(prefix.clocks);

    constexpr std::uint64_t read_delay = 8;
    constexpr std::uint64_t quiet_read_clocks = read_delay - 2;
    constexpr std::uint64_t board_ticks_per_cclk = 2;
    constexpr auto response_at = first_tick + (quiet_read_clocks * board_ticks_per_cclk);
    require(first.application.before_instruction(read_pc) == SharcApplicationIo::Cycle::waiting,
            "The original IOP contract did not hold the authored read");
    const auto admitted = first.application.quiet_application_clocks(read_delay);
    require(admitted == quiet_read_clocks, "The fixture lost the held read delivery deadline");
    const auto calendar_before = board.scheduler_.state();
    const std::array before{cores[0].state(), cores[1].state()};

    const auto window = board.speculate_sharc_pair(response_at + board_ticks_per_cclk);
    if (!window) { throw std::runtime_error("The waiting read blocked its independent peer"); }
    require(window->window.held_reads == std::array{true, false} &&
                window->window.before == response_at &&
                window->window.advances[0].events == quiet_read_clocks &&
                window->progress[0].instructions == 0 &&
                window->progress[1].instructions == quiet_read_clocks &&
                cores[0].state() == before[0] &&
                peer.memory.read({.address = ram + 1}) == peer_word &&
                first.application.quiet_application_clocks(read_delay) == admitted,
            "A speculative read changed the core or captured data before delivery");
    board.abort_sharc_pair(*window);
    require(cores[0].state() == before[0] && cores[1].state() == before[1] &&
                peer.memory.read({.address = ram + 1}) == 0 &&
                first.application.quiet_application_clocks(read_delay) == admitted &&
                board.scheduler_.state() == calendar_before,
            "The earlier ARM observer did not restore the peer and preserve the pending read");

    require(board.advance_sharc_application_pair(response_at - 1) && !board.event_faulted(),
            "The paired waiting interval did not publish");
    const auto &phase = board.scheduler_.state();
    require(first.application.quiet_application_clocks(read_delay) == 0 &&
                first.application.instruction_pending() && cores[0].state() == before[0] &&
                peer.memory.read({.address = ram + 1}) == peer_word &&
                phase.sources[first_dsp_event].next == response_at &&
                phase.sources[peer_dsp_event].next == response_at + 1,
            "The held read aged past delivery or lost the next DSP event");
    board.audio_clock_ = SharcClockRatio{.numerator = board_ticks_per_cclk};
    board.arm_boundary(response_at);
    require(!board.event_faulted() && cores[0].state().registers.pc == read_pc + 1 &&
                cores[0].state().progress.instructions == before[0].progress.instructions + 1 &&
                !first.application.instruction_pending(),
            "The delivered response did not retire exactly one receiving instruction");
  }

  static void verify_independent_calendar(bool parked) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    board.scheduler_.park(peer_dsp_event);
    board.scheduler_.park(serial_event);
    board.scheduler_.rearm(serial_event, io_deadline);
    if (!parked) {
      constexpr std::uint32_t flag1_direction = 1U << 3U;
      constexpr std::uint32_t flag1_level = 1U << 2U;
      auto registers = cores[1].registers();
      registers.flags = flag1_direction;
      registers.flag_latches = flag1_level;
      cores[1].set_registers(registers);
      board.scheduler_.rearm(peer_dsp_event, io_deadline);
    }
    const auto initial = board.scheduler_.state();
    board.word_serial_cursor_ = first_tick;
    board.serial_cadence_.emplace(SharcClockRatio{.numerator = 2});
    const auto plan = board.plan_sharc_application_pair(parked ? io_deadline : proposed_deadline);
    if (!plan) { throw std::runtime_error("An inactive peer blocked the independent calendar"); }
    require(plan->before == io_deadline && plan->advances[0].events == prefix_clocks &&
                plan->advances[1].events == 0 && board.scheduler_.state() == initial,
            "The independent calendar crossed an upcoming device event");
    board.dsp_devices_.front().memory.begin_ram_window(0);
    McuStartupIo::PendingSharcPair grant{.window = *plan,
                                         .initial = {cores[0].save(), std::nullopt},
                                         .progress = {{{.clocks = prefix_clocks,
                                                        .instructions = prefix_clocks,
                                                        .last_issue = prefix_clocks - 1},
                                                       {}}}};
    board.stamp_sharc_pair(grant);
    board.publish_sharc_pair(grant);
    const auto &published = board.scheduler_.state().sources;
    require(published[first_dsp_event].next == io_deadline &&
                published[first_dsp_event].sequence == prefix_clocks &&
                published[peer_dsp_event] == initial.sources[peer_dsp_event] &&
                published[serial_event] == initial.sources[serial_event] &&
                board.word_serial_cursor_ == first_tick,
            "Independent publication changed an inactive peer or an upcoming serial event");
  }

  static void verify_projected_word_deadline() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    for (auto &core : cores) { core.reset(entry); }
    couple(board);
    board.scheduler_.park(peer_dsp_event);
    board.scheduler_.park(serial_event);
    board.scheduler_.rearm(serial_event, io_deadline);
    board.word_serial_cursor_ = first_tick;

    const auto plan = board.plan_sharc_application_pair(proposed_deadline);
    require(plan && plan->before == io_deadline && plan->advances[0].events == prefix_clocks &&
                plan->advances[1].events == 0 && board.word_serial_cursor_ == first_tick,
            "The projected word deadline did not bound the independent native grant");

    board.scheduler_.park(first_dsp_event);
    constexpr auto midi_deadline = first_tick + 2;
    queue_midi(board, midi_deadline);
    board.arm_boundary(midi_deadline);
    require(!board.event_faulted() && board.word_serial_cursor_ == first_tick &&
                board.scheduler_.state().sources[serial_event].next == io_deadline &&
                !board.scheduler_.state().sources[midi_event].next,
            "The MIDI delivery changed an independent serial projection");
  }

  static void verify_masked_interrupt_window() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, words, iop_pc);
    bind(board, native, words);
    couple(board);
    auto &core = cores.front();
    auto &startup = board.dsp_devices_.front().startup;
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
    auto &application = board.dsp_devices_.front().application;
    auto &startup = board.dsp_devices_.front().startup;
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
    const auto masked = startup.run_application_window(core, window);
    require(masked.instructions == window.cycles && core.interrupt_latched(dai_interrupt_source),
            "The native owner missed sampling the pending DAI request");
    startup.abort_application_window();
    core.restore(initial);

    registers.mode1 |= interrupt_enable;
    registers.imask |= dai_mask;
    core.set_registers(registers);
    require(startup.application_window_limit(core, window) == 0 &&
                !core.interrupt_latched(dai_interrupt_source),
            "A new eligible DAI interrupt was admitted into a native window");
    registers.imaskp |= dai_mask;
    core.set_registers(registers);
    require(startup.application_window_limit(core, window) == window.cycles,
            "An in-service DAI request blocked its native handler");
    const auto in_service = startup.run_application_window(core, window);
    require(in_service.instructions == window.cycles &&
                !core.interrupt_latched(dai_interrupt_source),
            "Sampling an in-service request created a second interrupt latch");
    startup.abort_application_window();
  }

  static void verify_arm_runs_during_sharc_windows(bool shared_read, bool private_ram = false) {
    constexpr std::array register_code{nop, nop, nop, nop, read_absolute | dai_pin, nop};
    const auto &dsp_code = private_ram ? words : register_code;
    constexpr std::uint32_t arm_entry = 0x1000;
    constexpr std::uint32_t read_address = 0x5000;
    constexpr std::uint32_t read_value = 0xabc123;
    constexpr std::uint32_t reset_status = 0x01c110e4;
    constexpr std::array arm_code{
        std::byte{0x00}, std::byte{0x00}, std::byte{0x91}, std::byte{0xe5}, // LDR r0, [r1]
        std::byte{0x00}, std::byte{0x00}, std::byte{0xa0}, std::byte{0xe1}, // NOP
        std::byte{0x00}, std::byte{0x00}, std::byte{0xa0}, std::byte{0xe1}, // NOP
        std::byte{0x00}, std::byte{0x00}, std::byte{0xa0}, std::byte{0xe1}, // NOP
        std::byte{0x00}, std::byte{0x00}, std::byte{0xa0}, std::byte{0xe1}, // NOP
        std::byte{0x00}, std::byte{0x00}, std::byte{0xa0}, std::byte{0xe1}, // NOP
    };
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, dsp_code, iop_pc);
    bind(board, native, dsp_code);
    couple(board);
    constexpr auto publication = io_deadline + 8;
    board.scheduler_.park(serial_event);
    board.scheduler_.rearm(serial_event, publication);
    queue_midi(board, publication);

    const std::array entries{arm_entry};
    const std::array spans{
        armv5::CodeSpan{.address = arm_entry, .bytes = arm_code, .processor_modes = {}}};
    const std::array variants{armv5::CodeVariant{.spans = spans, .entries = entries}};
    const std::array layout{
        armv5::RegionLayout{.address = arm_entry, .size = arm_code.size(), .executable = true}};
    const std::array layouts{armv5::VariantLayout{.regions = layout}};
    const auto arm_native = armv5::Core::compile({.identity = "independent-firmware-owners",
                                                  .variants = variants,
                                                  .layouts = layouts,
                                                  .transitions = {},
                                                  .interrupt_vectors = {}});
    auto arm_bytes = arm_code;
    const std::array arm_memory{armv5::Memory::Region{
        .address = arm_entry, .bytes = arm_bytes, .writable = false, .executable = true}};
    const armv5::Io arm_io{.owner = &board,
                           .read = [](void *owner,
                                      std::uint32_t address,
                                      unsigned int /*width*/,
                                      std::uint32_t &value) noexcept {
                             auto &vm = *static_cast<McuStartupIo *>(owner);
                             if (!vm.pending_sharc_pair_) { return false; }
                             const auto &pair = *vm.pending_sharc_pair_;
                             if (pair.running != std::array{true, true} &&
                                 std::ranges::any_of(pair.progress, [](const auto &progress) {
                                   return progress.ram_packets == 0;
                                 })) {
                               return false;
                             }
                             if (address == reset_status) {
                               const auto io = vm.callbacks();
                               return io.read(io.owner, address, sizeof(value), value);
                             }
                             if (address != read_address) { return false; }
                             value = read_value;
                             return true;
                           }};
    armv5::Core arm({.regions = arm_memory}, arm_io);
    static_cast<void>(arm.install(arm_native, 0));
    arm.reset(arm_entry);
    auto registers = arm.registers();
    registers.r[1] = shared_read ? reset_status : read_address;
    arm.set_registers(registers);
    board.bind_core(arm);
    board.arm_cycles_ = first_tick;
    const auto initial = board.scheduler_.state();
    require(board.next_arm_event_cycle() == io_deadline &&
                board.arm_sharc_window_.has_value() != private_ram &&
                board.pending_sharc_pair_.has_value() == private_ram &&
                board.scheduler_.state() == initial,
            "The native foreground prefix did not publish its deadline for ARM");
    constexpr auto clocks = io_deadline - first_tick;
    board.publish_arm_grant(0, clocks);
    const auto result = board.run_arm_until(clocks, {});
    if (shared_read) {
      require(result.execution == armv5::ExecutionState::yielded && arm.registers().r[0] == 1 &&
                  !board.pending_sharc_pair_ && board.scheduler_.state().frontier < io_deadline &&
                  cores.front().state().registers.pc < iop_pc &&
                  cores.back().state().registers.pc < iop_pc &&
                  board.dsp_devices_.front().memory.read({.address = ram + 1}) == 0 &&
                  board.dsp_devices_.back().memory.read({.address = ram + 1}) == 0,
              "An early shared read kept SHARC work beyond its visibility boundary");
      return;
    }
    require(result.execution == armv5::ExecutionState::ready &&
                result.progress.base_cycles == clocks && arm.registers().r[0] == read_value &&
                board.pending_sharc_pair_ && board.scheduler_.state() == initial,
            "ARM did not complete its read while both SHARC results were outstanding");
    board.settle_sharc_pair(io_deadline);
    require(board.paired_native_clocks_ ==
                    std::array<std::uint64_t, 2>{prefix_clocks, prefix_clocks} &&
                cores.front().state().registers.pc == iop_pc &&
                cores.back().state().registers.pc == iop_pc,
            "The SHARC owners did not publish at the shared boundary");
    if (private_ram) {
      require(board.dsp_devices_.front().memory.read({.address = ram + 1}) == first_word &&
                  board.dsp_devices_.back().memory.read({.address = ram + 1}) == peer_word,
              "The publication lost either owner's native SRAM store");
    }
  }

  static void verify_single_native_owner(bool parked) {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto first_native = prepare(board, words, iop_pc);
    constexpr auto peer_pc = entry + long_prefix_clocks + 1;
    const auto peer_native = prepare(board, longer_words, peer_pc);
    bind_owner(board, 0, first_native, words);
    bind_owner(board, 1, peer_native, longer_words);
    couple(board);
    board.scheduler_.park(peer_dsp_event);
    constexpr auto peer_start = io_deadline + 2;
    if (!parked) { board.scheduler_.rearm(peer_dsp_event, peer_start); }
    const auto peer_before = board.scheduler_.state().sources[peer_dsp_event];
    const auto peer_core = cores[1].state();
    auto &[first, peer] = board.dsp_devices_;
    constexpr auto horizon = proposed_deadline + 8;
    auto grant = board.speculate_sharc_pair(horizon);
    if (!grant) { throw std::runtime_error("The independent owner could not reach its IOP event"); }
    require(grant->window.before == io_deadline && grant->window.advances[1].events == 0 &&
                grant->progress[0].clocks == prefix_clocks && grant->progress[1].clocks == 0 &&
                cores[1].state() == peer_core && peer.memory.read({.address = ram + 1}) == 0,
            "An absent peer was run or speculative peer work survived the earlier IOP event");
    board.publish_sharc_pair(*grant);
    const auto &published = board.scheduler_.state();
    require(!board.event_faulted() && published.sources[peer_dsp_event] == peer_before &&
                published.sources[first_dsp_event].next == io_deadline &&
                first.memory.read({.address = ram + 1}) == first_word &&
                board.paired_native_clocks_ == std::array<std::uint64_t, 2>{prefix_clocks, 0},
            "Independent execution changed a peer deadline or published incorrect owner effects");
  }

  static void verify_calendar_publication() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    constexpr auto owner_pc = entry + long_prefix_clocks + 1;
    constexpr auto fence = first_tick + (std::uint64_t{2} * long_prefix_clocks);
    constexpr auto horizon = fence + 4;
    const auto native = prepare(board, longer_words, owner_pc);
    bind(board, native, longer_words);
    couple(board);
    start_timer(board, {.period = 4});
    constexpr auto midi_deadline = fence + 2;
    queue_midi(board, midi_deadline);

    const auto initial = board.scheduler_.state();
    board.pending_sharc_pair_ = board.speculate_sharc_pair(horizon);
    require(board.pending_sharc_pair_ && board.pending_sharc_pair_->window.before == fence,
            "The first real SHARC IOP operation did not shorten the paired calendar grant");
    board.settle_sharc_pair(fence - 2);
    require(board.scheduler_.state() == initial && board.paired_grants_ == 0 &&
                timer_counter(board) == 0,
            "The early ARM boundary published a partial DSP and serial interval");
    require(board.advance_sharc_application_pair(horizon - 1) && !board.event_faulted(),
            "The paired DSPs and serial owner did not publish their common interval");

    const auto &published = board.scheduler_.state();
    const auto &sources = published.sources;
    constexpr auto last_peer_clock = fence - 1;
    require(published.frontier == last_peer_clock && sources[first_dsp_event].next == fence &&
                sources[peer_dsp_event].next == fence + 1 &&
                sources[midi_event].next == midi_deadline,
            "Paired publication moved an IOP or external event from its exact clock");
    constexpr auto timer_edges = 3;
    require(sources[timer_match_event].sequence == 0 &&
                sources[timer_match_event].next == first_auxclk + (timer_edges * auxclk_period) &&
                timer_counter(board) == 0,
            "The paired DSP publication consumed timer state before the compare");
    constexpr std::array<std::uint64_t, 2> published_clocks{long_prefix_clocks, long_prefix_clocks};
    require(board.paired_grants_ == 1 && board.paired_native_clocks_ == published_clocks &&
                board.paired_ram_packets_ == published_clocks &&
                cores[0].registers().pc == owner_pc && cores[1].registers().pc == owner_pc,
            "The calendar published the wrong DSP or serial progress before the IOP boundary");
    require(board.dsp_devices_[0].memory.read({.address = ram + 1}) == first_word &&
                board.dsp_devices_[1].memory.read({.address = ram + 1}) == peer_word,
            "The published native window lost or crossed the physical SRAM writes");
  }

  static void verify_variable_publication() {
    McuStartupIo board(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    board.bind_dsps(cores);
    const auto native = prepare(board, variable_words, variable_iop_pc);
    bind(board, native, variable_words);
    couple(board);
    start_timer(board, {.period = 1, .first_edge = grouped_boundary});
    const auto initial = board.scheduler_.state();
    const std::array initial_owners{cores[0].state(), cores[1].state()};
    board.pending_sharc_pair_ = board.speculate_sharc_pair(grouped_boundary + 3);
    require(board.pending_sharc_pair_ &&
                board.pending_sharc_pair_->window.before == grouped_boundary,
            "The native prefix and branch did not reach the tied Timer64P and IOP boundary");
    constexpr auto last_issue = peer_tick + ((grouped_instructions - 1) * 2);
    board.settle_sharc_pair(last_issue - 1);
    require(board.scheduler_.state() == initial && cores[0].state() == initial_owners[0] &&
                cores[1].state() == initial_owners[1] && timer_counter(board) == 0,
            "An early ARM observation kept partial native branch or timer effects");
    require(board.advance_sharc_application_pair(grouped_boundary + 2) && !board.event_faulted(),
            "The same timed prefix failed to publish after fresh owner grants");
    const auto &published = board.scheduler_.state();
    const auto &sources = published.sources;
    require(sources[first_dsp_event].sequence == grouped_instructions &&
                sources[peer_dsp_event].sequence == grouped_instructions &&
                sources[first_dsp_event].next == grouped_boundary &&
                sources[peer_dsp_event].next == grouped_boundary + 1 &&
                published.frontier == last_issue &&
                board.paired_native_clocks_ ==
                    std::array<std::uint64_t, 2>{grouped_clocks, grouped_clocks} &&
                cores[0].registers().pc == variable_iop_pc &&
                cores[1].registers().pc == variable_iop_pc,
            "A multi-cycle native branch changed the DSP event count or device ordering");
    const auto tied = board.scheduler_.claim();
    if (!tied) { throw std::runtime_error("The native publication lost the next board event"); }
    require(tied->event.source == timer_match_event && tied->event.timestamp == grouped_boundary &&
                timer_counter(board) == 0,
            "The native publication took the tied timer edge before the board could dispatch it");
    board.dispatch(tied->event);
    require(timer_counter(board) == 1 && !board.event_faulted() &&
                sources[first_dsp_event].next == grouped_boundary,
            "Timer64P did not complete before the DSP IOP event at the tied tick");
  }

  static void setup_refill(McuStartupIo &board, const sharc::NativeImage &native) {
    bind(board, native, refill_words);
    couple(board);
    board.audio_clock_ = SharcClockRatio{.numerator = 2};
    start_timer(board, {.period = 1, .first_edge = refill_boundary});
    board.arm_cycles_ = refill_boundary - 1;
  }

  static void verify_refill_publication() {
    McuStartupIo board(PllResetCause::power_on);
    McuStartupIo reference(PllResetCause::power_on);
    std::array<sharc::Core, 2> cores;
    std::array<sharc::Core, 2> scalar;
    board.bind_dsps(cores);
    reference.bind_dsps(scalar);
    const auto native = prepare(board, refill_words, variable_iop_pc);
    setup_refill(board, native);
    setup_refill(reference, native);
    const auto initial = board.scheduler_.state();
    board.pending_sharc_pair_ = board.speculate_sharc_pair(refill_boundary);
    if (!board.pending_sharc_pair_) {
      throw std::runtime_error("The board refused a JUMP issued before the exact serial cutoff");
    }
    const auto &first = board.pending_sharc_pair_->progress[0];
    const auto &peer = board.pending_sharc_pair_->progress[1];
    require(first.clocks == grouped_clocks && peer.clocks == grouped_clocks &&
                first.last_issue == 2 && peer.last_issue == 2 && first.ram_packets == 2 &&
                peer.ram_packets == 2,
            "The native clocks or RAM packets changed at the short issue deadline");
    constexpr std::uint64_t early_arm_observer = 103;
    board.settle_sharc_pair(early_arm_observer);
    require(board.scheduler_.state() == initial && cores[0].state() == scalar[0].state() &&
                cores[1].state() == scalar[1].state() &&
                board.dsp_devices_[0].memory.read({.address = ram + 1}) == 0 &&
                board.dsp_devices_[1].memory.read({.address = ram + 1}) == 0,
            "An early ARM boundary retained a speculative write or refill");
    require(board.advance_sharc_application_pair(refill_boundary - 1) && !board.event_faulted(),
            "The replay could not publish the native interval before Timer64P");
    while (const auto next = reference.scheduler_.next()) {
      if (next->timestamp >= refill_boundary) { break; }
      require(reference.scheduler_.claim().has_value(), "The scalar calendar lost its next event");
      reference.dispatch(*next);
      require(!reference.event_faulted(), "The ordinary board dispatch failed before Timer64P");
    }
    require(board.scheduler_.state() == reference.scheduler_.state() &&
                cores[0].state() == scalar[0].state() && cores[1].state() == scalar[1].state() &&
                board.dsp_devices_[0].memory.read({.address = ram + 1}) == first_word &&
                board.dsp_devices_[1].memory.read({.address = ram + 1}) == peer_word,
            "The grouped refill diverged from ordinary board dispatch");
    const auto tied = board.scheduler_.next();
    require(tied && tied->source == timer_match_event && tied->timestamp == refill_boundary &&
                timer_counter(board) == 0,
            "The grouped refill displaced the Timer64P edge tied with SPORT");
  }
};

} // namespace lead_a1

int main(int argc, char **argv) try {
  if (argc == 2 && std::string_view(argv[1]) == "--parallel-arm-only") {
    lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(false);
    lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(true);
    return 0;
  }
  if (argc == 2 && std::string_view(argv[1]) == "--refill-only") {
    lead_a1::PairedRamGrantFixture::verify_refill_publication();
    return 0;
  }
  lead_a1::PairedRamGrantFixture::verify_shaper_write_guard();
  lead_a1::PairedRamGrantFixture::verify_wait_boundaries();
  lead_a1::PairedRamGrantFixture::verify_calendar(false);
  lead_a1::PairedRamGrantFixture::verify_calendar(true);
  lead_a1::PairedRamGrantFixture::verify_timed_entry();
  lead_a1::PairedRamGrantFixture::verify_grant_reaches_published_deadline();
  lead_a1::PairedRamGrantFixture::verify_timer_calendar();
  lead_a1::PairedRamGrantFixture::verify_held_read_deadline(false);
  lead_a1::PairedRamGrantFixture::verify_held_read_deadline(true);
  lead_a1::PairedRamGrantFixture::verify_variable_calendar(false);
  lead_a1::PairedRamGrantFixture::verify_variable_calendar(true);
  lead_a1::PairedRamGrantFixture::verify_refill_calendar();
  lead_a1::PairedRamGrantFixture::verify_independent_calendar(false);
  lead_a1::PairedRamGrantFixture::verify_independent_calendar(true);
  lead_a1::PairedRamGrantFixture::verify_projected_word_deadline();
  if (argc == 2 && std::string_view(argv[1]) == "--calendar-only") { return 0; }
  if (argc != 1) {
    throw std::invalid_argument(
        "Expected --calendar-only, --parallel-arm-only, --refill-only or no arguments");
  }
  lead_a1::PairedRamGrantFixture::verify_native_sram();
  lead_a1::PairedRamGrantFixture::verify_masked_interrupt_window();
  lead_a1::PairedRamGrantFixture::verify_sampled_requests_during_owner_window();
  lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(false);
  lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(true);
  lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(false, true);
  lead_a1::PairedRamGrantFixture::verify_arm_runs_during_sharc_windows(true, true);
  lead_a1::PairedRamGrantFixture::verify();
  lead_a1::PairedRamGrantFixture::verify_installed_wait();
  lead_a1::PairedRamGrantFixture::verify_retained_native_prefix(false);
  lead_a1::PairedRamGrantFixture::verify_retained_native_prefix(true);
  lead_a1::PairedRamGrantFixture::verify_one_issue_before_peer_effect();
  lead_a1::PairedRamGrantFixture::verify_held_read_publication();
  lead_a1::PairedRamGrantFixture::verify_single_native_owner(true);
  lead_a1::PairedRamGrantFixture::verify_single_native_owner(false);
  lead_a1::PairedRamGrantFixture::verify_calendar_publication();
  lead_a1::PairedRamGrantFixture::verify_variable_publication();
  lead_a1::PairedRamGrantFixture::verify_refill_publication();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
