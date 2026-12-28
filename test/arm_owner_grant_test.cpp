// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>

namespace {
constexpr std::uint32_t entry = 0x1000;
constexpr std::uint32_t unmask_successor = 0x1014;
constexpr std::uint32_t iterations = 400;
constexpr std::uint64_t first_stop = 300;
constexpr std::uint64_t second_stop = 600;
constexpr std::uint64_t entry_deadline = 3'000;

enum class Route : std::uint8_t { irq, fiq, both };
constexpr std::uint32_t irq_vector = 0x18, fiq_vector = 0x1c;
constexpr std::uint32_t irq_mode = 0x12, fiq_mode = 0x11;
constexpr std::uint32_t processor_mode_mask = 0x1f;
constexpr std::size_t instruction_bytes = 4;
using Program = std::array<std::byte, 7 * instruction_bytes>;
constexpr std::array vectors{irq_vector, fiq_vector};
constexpr std::array vector_code{std::byte{0},
                                 std::byte{0},
                                 std::byte{0xa0},
                                 std::byte{0xe1},
                                 std::byte{0},
                                 std::byte{0},
                                 std::byte{0xa0},
                                 std::byte{0xe1}};

void require(bool pass, const char *message) {
  if (!pass) { throw std::runtime_error(message); }
}

template <std::size_t Count>
auto little_endian_code(const std::array<std::uint32_t, Count> &words) {
  constexpr unsigned int bits_per_byte = 8;
  std::array<std::byte, Count * instruction_bytes> bytes{};
  for (std::size_t index = 0; index < words.size(); ++index) {
    for (std::size_t byte = 0; byte < instruction_bytes; ++byte) {
      bytes[(index * instruction_bytes) + byte] =
          static_cast<std::byte>(words[index] >> (bits_per_byte * byte));
    }
  }
  return bytes;
}

Program program(Route route) {
  constexpr std::array unmask{0xe321f053U, 0xe321f093U, 0xe321f013U};
  const auto enable = unmask.at(static_cast<std::size_t>(route));
  const std::array<std::uint32_t, 7> words{
      0xe02006e0, 0xe280009b, 0xe2511001, 0x1afffffb, enable, 0xe2800004, 0xe1a00000};
  return little_endian_code(words);
}

void configure(lead_a1::McuStartupIo &board, Route route) {
  constexpr std::uint32_t global_enable = 0xfffee010;
  constexpr std::uint32_t host_enable = 0xfffef500;
  constexpr std::uint32_t uart_channel_map = 0xfffee435;
  constexpr std::uint32_t peer_channel_map = 0xfffee401;
  constexpr std::uint32_t enable_event = 0xfffee028;
  constexpr std::uint32_t set_event = 0xfffee020;
  constexpr std::uint32_t uart_power = 0x01d0c030;
  constexpr std::uint32_t uart_interrupt_enable = 0x01d0c004;
  constexpr unsigned int uart_source = 53;
  const auto io = board.callbacks();
  const auto write = [&](std::uint32_t address, unsigned int width, std::uint32_t value) {
    require(io.write(io.owner, address, width, value), "Board setup write failed");
  };
  write(global_enable, 4, 1);
  write(host_enable, 4, 3);
  write(uart_channel_map, 1, route == Route::fiq ? 0 : 2);
  if (route == Route::both) {
    write(peer_channel_map, 1, 0);
    write(enable_event, 4, 1);
    write(set_event, 4, 1);
  }
  write(enable_event, 4, uart_source);
  write(uart_power, 4, 1U << 13);
  write(uart_interrupt_enable, 4, 1);
  constexpr std::array<std::uint8_t, 2> bytes{0x90, 0x40};
  board.queue_uart1_receive({.start = 0, .cycles_per_byte = first_stop}, bytes);
  require(board.next_event_cycle() == first_stop, "First byte stop-bit deadline changed");
}

armv5::State execute(const armv5::NativeImage &image, Program code, Route route, bool bounded) {
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  configure(board, route);
  auto exception_code = vector_code;
  const std::array regions{
      armv5::Memory::Region{
          .address = irq_vector, .bytes = exception_code, .writable = false, .executable = true},
      armv5::Memory::Region{
          .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  board.bind_core(core);
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = iterations;
  core.set_registers(registers);
  static_cast<void>(core.install(image, 0));
  bool saw_first{};
  bool saw_second{};
  unsigned int grants{};
  std::optional<armv5::InterruptRequest> pending;
  while (core.state().progress.base_cycles < entry_deadline) {
    const auto now = core.state().progress.base_cycles;
    board.arm_boundary(now);
    const auto lines = board.interrupt_lines();
    if (now < first_stop) {
      require(!lines.irq && lines.fiq == (route == Route::both),
              "The UART interrupt became visible before its first stop bit");
    } else {
      require(lines.irq == (route != Route::fiq) && lines.fiq == (route != Route::irq),
              "UART1 receiver must use its configured interrupt route");
      saw_first = true;
    }
    saw_second |= now >= second_stop;
    if (const auto interrupt = board.ready_interrupt(lines)) {
      const auto expected = route == Route::irq ? armv5::InterruptRequest::Kind::irq
                                                : armv5::InterruptRequest::Kind::fiq;
      require(interrupt->kind == expected, "Wrong eligible interrupt");
      pending = interrupt;
      break;
    }
    const auto deadline = board.next_event_cycle().value_or(entry_deadline);
    const auto event =
        bounded || (!lines.irq && !lines.fiq) ? core.run_until(deadline, lines) : core.run(1);
    require(!board.fault() && event.execution == armv5::ExecutionState::ready &&
                event.progress.instructions > 0,
            "ARM grant failed to progress to the next owner boundary");
    ++grants;
  }
  const auto final = core.state();
  if (!pending) { throw std::runtime_error("Interrupt did not become eligible"); }
  require(saw_first && saw_second && final.registers.r[15] == unmask_successor &&
              final.progress.instructions == 4ULL * iterations + 1 &&
              final.progress.base_cycles == 6ULL * iterations + 1,
          "Guest must retire the unmask instruction before delivering the IRQ");
  constexpr unsigned int single_step_calls = 1'402;
  constexpr unsigned int both_lines_single_step_calls = 1'601;
  const auto unbounded_calls =
      route == Route::both ? both_lines_single_step_calls : single_step_calls;
  require(grants == (bounded ? 3 : unbounded_calls), "Incorrect native grant count");
  core.interrupt(*pending);
  const auto after = core.state();
  const auto fast = pending->kind == armv5::InterruptRequest::Kind::fiq;
  require(after.registers.r[15] == (fast ? fiq_vector : irq_vector) &&
              after.registers.r[14] == unmask_successor + instruction_bytes &&
              (after.registers.cpsr & processor_mode_mask) == (fast ? fiq_mode : irq_mode) &&
              after.registers.spsr == final.registers.cpsr &&
              after.progress.base_cycles == final.progress.base_cycles + 3 &&
              after.progress.instructions == final.progress.instructions,
          "The CPU must enter the selected exception with the correct saved PC and status");
  std::cout << grants << " grants to " << final.progress.base_cycles << " ARM cycles, "
            << after.progress.base_cycles << " cycles at the exception vector\n";
  return after;
}

void compare(Route route) {
  const auto code = program(route);
  const std::array entries{irq_vector, fiq_vector, entry, unmask_successor};
  const std::array normal{irq_mode};
  const std::array fast{fiq_mode};
  const std::array spans{armv5::CodeSpan{.address = irq_vector,
                                         .bytes = std::span(vector_code).first(4),
                                         .processor_modes = normal},
                         armv5::CodeSpan{.address = fiq_vector,
                                         .bytes = std::span(vector_code).last(4),
                                         .processor_modes = fast},
                         armv5::CodeSpan{.address = entry, .bytes = code, .processor_modes = {}}};
  const std::array variants{armv5::CodeVariant{.spans = spans, .entries = entries}};
  const std::array layouts{
      armv5::RegionLayout{.address = irq_vector, .size = vector_code.size(), .executable = true},
      armv5::RegionLayout{.address = entry, .size = code.size(), .executable = true}};
  const std::array memories{armv5::VariantLayout{.regions = layouts}};
  const auto image = lead_a1::prepare_arm({.identity = "owned UART IRQ horizon",
                                           .variants = variants,
                                           .layouts = memories,
                                           .transitions = {},
                                           .interrupt_vectors = vectors});
  const auto reference = execute(image, code, route, false);
  require(execute(image, code, route, true) == reference, "Owner grants change ARM state");
}

void dense_register_joins() {
  // Dense enough to exercise the large-function Apple Silicon compiler.
  constexpr std::array pair{
      0xe3100001U, // TST R0, #1
      0x00811002U, // ADDEQ R1, R1, R2
      0x10822001U, // ADDNE R2, R2, R1
      0xe2800001U, // ADD R0, R0, #1
  };
  constexpr unsigned steps = 64;
  constexpr auto body = steps * pair.size();
  std::array<std::uint32_t, body + 1> words{};
  for (unsigned index = 0; index < steps; ++index) {
    std::ranges::copy(pair, words.begin() + (index * pair.size()));
  }
  constexpr std::uint32_t branch_to_entry = 0xeafffefeU;
  words.back() = branch_to_entry;
  constexpr std::array increments{1U, 3U, 5U};
  const std::array entries{entry};
  std::array<decltype(little_endian_code(words)), increments.size()> programs{};
  std::array<armv5::CodeSpan, increments.size()> spans{};
  std::array<armv5::CodeVariant, increments.size()> variants{};
  for (unsigned id = 0; id < variants.size(); ++id) {
    for (unsigned index = 1; index <= steps; ++index) {
      words[(index * pair.size()) - 1] = pair.back() + increments[id] - 1;
    }
    programs[id] = little_endian_code(words);
    spans[id] = {.address = entry, .bytes = programs[id], .processor_modes = {}};
    variants[id] = {.id = id, .spans = std::span(spans).subspan(id, 1), .entries = entries};
  }
  const auto image = lead_a1::prepare_arm({.identity = "owned register joins",
                                           .variants = variants,
                                           .layouts = {},
                                           .transitions = {},
                                           .interrupt_vectors = {}});
  for (unsigned id = 0; id < variants.size(); ++id) {
    const std::array regions{armv5::Memory::Region{
        .address = entry, .bytes = programs[id], .writable = false, .executable = true}};
    armv5::Core core({.regions = regions});
    core.reset(entry);
    auto initial = core.registers();
    initial.r[1] = 1;
    initial.r[2] = 2;
    constexpr unsigned preserved = 11;
    constexpr std::uint32_t marker = 0xbada55;
    initial.r[preserved] = marker;
    core.set_registers(initial);
    static_cast<void>(core.install(image, id));
    constexpr auto cut = (body / 2) + 1;
    const auto before = core.run_until(cut);
    constexpr std::uint32_t zero = 1U << 30;
    require(before.execution == armv5::ExecutionState::ready &&
                core.registers().r.back() == entry + cut * instruction_bytes &&
                (core.registers().cpsr & zero) != 0,
            "The ARM grant lost the predicate before a conditional update");
    constexpr auto passes = 2;
    constexpr auto end = passes * (body + 3);
    const auto after = core.run_until(end);
    auto expected = initial.r;
    for (unsigned index = 0; index < passes * steps; ++index) {
      const auto sum = std::uint64_t{expected[1]} + expected[2];
      expected[1 + (index % 2)] = static_cast<std::uint32_t>(sum);
      expected[0] += increments[id];
    }
    require(after.execution == armv5::ExecutionState::ready &&
                core.state().progress.instructions == passes * words.size() &&
                core.registers().r == expected && (core.registers().cpsr & zero) == 0,
            "Predication, reentry or the back edge corrupted the ARM register file");
  }
}

void stable_status_grant() {
  constexpr std::uint32_t i2c_status = 0x01e28008;
  constexpr std::uint32_t i2c_receive = 0x01e28018;
  constexpr std::uint32_t reset_status = 0x410;
  constexpr std::uint64_t board_start = 100;
  constexpr std::uint64_t core_start = 70;
  constexpr std::uint64_t wire_cycles = 30;
  constexpr std::uint64_t turn_cycles = 5;
  constexpr std::uint64_t turns = wire_cycles / turn_cycles;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  board.arm_boundary(board_start);
  constexpr std::array<std::uint8_t, 1> message{0xf8};
  board.queue_uart1_receive({.start = board_start, .cycles_per_byte = wire_cycles}, message);
  const auto io = board.callbacks();
  std::uint32_t value{};
  const auto offer = [&](std::uint32_t address, std::uint64_t first, std::uint64_t count) {
    return io.read_stable_word(
        io.owner,
        {.address = address, .first_cycle = first, .turn_cycles = turn_cycles, .turns = count},
        value);
  };
  board.publish_arm_interval(core_start, core_start + wire_cycles + 1);
  require(!offer(i2c_status, core_start, 2), "ARM polling grant crossed a UART deadline");
  board.publish_arm_interval(core_start, core_start + wire_cycles);
  require(offer(i2c_status, core_start, turns) && value == reset_status,
          "Stable I2C status failed within the exact ARM-clock grant");
  require(!offer(i2c_status, core_start - 1, 2) && !offer(i2c_status, core_start, turns + 1) &&
              !offer(i2c_receive, core_start, 2),
          "ARM poll certified an uncertified timestamp or a destructive read");
  board.queue_uart1_receive({.start = board_start + wire_cycles, .cycles_per_byte = wire_cycles},
                            message);
  require(!offer(i2c_status, core_start, turns), "ARM polling grant survived new external input");
  board.publish_arm_interval(core_start, core_start + wire_cycles);
  board.arm_boundary(board_start + wire_cycles);
  require(!offer(i2c_status, core_start, turns), "ARM polling grant survived a board boundary");
}

void stable_status_execution() {
  // LDR R4, [R5] / TST R4, #0x80 / BEQ entry.
  constexpr std::array words{0xe5954000U, 0xe3140080U, 0x0afffffcU};
  constexpr std::uint32_t i2c_status = 0x01e28008;
  constexpr std::uint32_t reset_status = 0x410;
  constexpr unsigned int base_register = 5;
  constexpr unsigned int result_register = 4;
  constexpr std::uint64_t board_start = 100;
  constexpr std::uint64_t turns = 6;
  constexpr std::uint64_t elapsed = 5 * turns;
  constexpr std::uint64_t retired = 3 * turns;
  auto code = little_endian_code(words);
  const std::array entries{entry};
  const std::array spans{armv5::CodeSpan{.address = entry, .bytes = code, .processor_modes = {}}};
  const std::array variants{armv5::CodeVariant{.spans = spans, .entries = entries}};
  const auto image = lead_a1::prepare_arm({.identity = "owned ARM I2C status polling",
                                           .variants = variants,
                                           .layouts = {},
                                           .transitions = {},
                                           .interrupt_vectors = {}},
                                          {.callbacks = {}, .stable_polling = true});
  const auto execute = [&](bool grant) {
    lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
    const std::array regions{armv5::Memory::Region{
        .address = entry, .bytes = code, .writable = false, .executable = true}};
    armv5::Core core({.regions = regions}, board.callbacks());
    board.bind_core(core);
    core.reset(entry);
    auto registers = core.registers();
    registers.r[base_register] = i2c_status;
    core.set_registers(registers);
    static_cast<void>(core.install(image, 0));
    board.arm_boundary(board_start);
    constexpr std::array<std::uint8_t, 1> message{0xf8};
    board.queue_uart1_receive({.start = board_start, .cycles_per_byte = elapsed}, message);
    if (grant) { board.publish_arm_interval(0, elapsed); }
    const auto result = core.run_until(elapsed, board.interrupt_lines());
    require(!board.fault() && result.execution == armv5::ExecutionState::ready &&
                result.progress ==
                    armv5::Progress{.instructions = retired, .base_cycles = elapsed} &&
                core.registers().r.back() == entry &&
                core.registers().r[result_register] == reset_status &&
                board.completed() == (grant ? 0 : turns) &&
                board.next_event_cycle() == board_start + elapsed,
            "Stable I2C polling changed the execution or UART publication boundary");
    return core.state();
  };
  require(execute(true) == execute(false), "Certified polling changed full ARM state");
}

enum class Boundary : std::uint8_t { transfer, unit };

void interrupt_after_code_transfer(Boundary boundary) {
  constexpr std::uint32_t target = 0x1100;
  constexpr std::uint32_t initial_r0 = 7;
  constexpr std::uint32_t system_mode = 0x1f;
  constexpr std::array normal{irq_mode};
  constexpr std::array system{system_mode};
  constexpr std::array irq_vectors{irq_vector};
  // B target, followed at the destination by ADD r0, r0, #1.
  constexpr auto branch_displacement = std::byte{0x3e};
  constexpr auto branch_opcode = std::byte{0xea};
  constexpr auto immediate_opcode = std::byte{0xe2};
  std::array branch{branch_displacement, std::byte{0}, std::byte{0}, branch_opcode};
  std::array destination{std::byte{1}, std::byte{0}, std::byte{0x80}, immediate_opcode};
  auto exception_code = vector_code;
  const std::array source_entries{entry};
  const std::array destination_entries{target, irq_vector};
  const std::array source_spans{
      armv5::CodeSpan{.address = entry, .bytes = branch, .processor_modes = system}};
  const std::array destination_spans{
      armv5::CodeSpan{.address = irq_vector,
                      .bytes = std::span(exception_code).first(4),
                      .processor_modes = normal},
      armv5::CodeSpan{.address = target, .bytes = destination, .processor_modes = system}};
  const std::array variants{
      armv5::CodeVariant{.spans = source_spans, .entries = source_entries},
      armv5::CodeVariant{.id = 1, .spans = destination_spans, .entries = destination_entries}};
  const std::array layouts{
      armv5::RegionLayout{.address = irq_vector, .size = vector_code.size(), .executable = true},
      armv5::RegionLayout{.address = entry, .size = branch.size(), .executable = true},
      armv5::RegionLayout{.address = target, .size = destination.size(), .executable = true}};
  const std::array memories{armv5::VariantLayout{.regions = layouts},
                            armv5::VariantLayout{.variant = 1, .regions = layouts}};
  const std::array transitions{
      armv5::CodeTransition{.source_variant = 0, .destination_variant = 1, .address = target}};
  const bool transfer = boundary == Boundary::transfer;
  const std::array code{source_spans.front(), destination_spans[0], destination_spans[1]};
  const std::array entries{entry, irq_vector};
  const std::array unified{armv5::CodeVariant{.spans = code, .entries = entries}};
  const auto image =
      transfer ? lead_a1::prepare_arm({.identity = "owned UART IRQ at a native transfer",
                                       .variants = variants,
                                       .layouts = memories,
                                       .transitions = transitions,
                                       .interrupt_vectors = irq_vectors})
               : lead_a1::prepare_arm({.identity = "owned UART IRQ at a unit boundary",
                                       .variants = unified,
                                       .layouts = std::span(memories).first(1),
                                       .transitions = {},
                                       .interrupt_vectors = irq_vectors},
                                      {.callbacks = {}, .arm_unit_bytes = target - entry});
  const std::array regions{
      armv5::Memory::Region{
          .address = irq_vector, .bytes = exception_code, .writable = false, .executable = true},
      armv5::Memory::Region{
          .address = entry, .bytes = branch, .writable = false, .executable = true},
      armv5::Memory::Region{
          .address = target, .bytes = destination, .writable = false, .executable = true}};
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  configure(board, Route::irq);
  armv5::Core core({.regions = regions}, board.callbacks());
  board.bind_core(core);
  core.reset(entry);
  auto registers = core.registers();
  registers.cpsr = system_mode;
  registers.r[0] = initial_r0;
  core.set_registers(registers);
  static_cast<void>(core.install(image, 0));
  const auto branch_result = core.run(1);
  const auto expected = transfer ? armv5::ExecutionState::transfer : armv5::ExecutionState::ready;
  require(branch_result.execution == expected && branch_result.progress.instructions == 1 &&
              core.state().registers.r[15] == target,
          "The source branch must retire at the declared native boundary");
  board.arm_boundary(first_stop);
  const auto lines = board.interrupt_lines();
  require(lines.irq && !lines.fiq, "The UART must assert IRQ at the branch destination");
  const auto before = core.state().progress;
  if (transfer) {
    require(!board.ready_interrupt(lines), "The transfer must defer IRQ");
    static_cast<void>(core.install(image, 1));
    require(!board.ready_interrupt(lines),
            "Installation leaves the transfer pending until execution");
    const auto grant = core.run_until(first_stop + instruction_bytes, lines);
    require(grant.execution == armv5::ExecutionState::ready && grant.progress.instructions == 0 &&
                grant.progress.base_cycles == 0 && core.state().registers.r[15] == target &&
                core.state().registers.r[0] == initial_r0,
            "The owner grant must settle the transfer before executing its destination");
  }
  const auto interrupt = board.ready_interrupt(lines);
  if (!interrupt || interrupt->kind != armv5::InterruptRequest::Kind::irq) {
    throw std::runtime_error("The owner must see IRQ as soon as the destination becomes ready");
  }
  core.interrupt(*interrupt);
  const auto after = core.state();
  require(after.registers.r[15] == irq_vector &&
              after.registers.r[14] == target + instruction_bytes &&
              after.registers.spsr == system_mode && after.registers.r[0] == initial_r0 &&
              after.progress.instructions == before.instructions &&
              after.progress.base_cycles == before.base_cycles + 3,
          "The IRQ must save the destination PC before its first instruction retires");
}

constexpr std::uint32_t timer_counter = 0x01c20010;
constexpr std::uint32_t timer_period = 0x01c20018;
constexpr std::uint32_t timer_control = 0x01c20020;
constexpr std::uint32_t timer_global = 0x01c20024;
constexpr std::uint32_t uart_base = 0x01d0c000;
constexpr std::uint32_t uart_power = uart_base + 0x30;
constexpr std::uint8_t note_on = 0x90;
constexpr std::uint64_t horizon = 620;
constexpr unsigned int program_words = 650;
using TimerProgram = std::array<std::byte, instruction_bytes * program_words>;

TimerProgram timer_program(bool change_period) {
  constexpr std::uint32_t nop = 0xe1a00000;
  constexpr std::array<unsigned int, 4> reads{19, 60, 220, 243};
  std::array<std::uint32_t, program_words> words{};
  words.fill(nop);
  for (std::uint32_t index = 0; index < reads.size(); ++index) {
    constexpr std::uint32_t ldr = 0xe5910000; // LDR Rn,[R1]
    words[reads[index]] = ldr | ((index + 2) << 12);
  }
  if (change_period) {
    constexpr unsigned int timer_write_instruction = 76;
    constexpr unsigned int uart_read_instruction = 143;
    constexpr std::uint32_t write_period = 0xe5818008; // STR R8,[R1,#8].
    constexpr std::uint32_t read_uart = 0xe59a9000;    // LDR R9,[R10].
    words[timer_write_instruction] = write_period;
    words[uart_read_instruction] = read_uart;
  }
  return little_endian_code(words);
}

void configure_timer(lead_a1::McuStartupIo &board, bool change_period) {
  const auto io = board.callbacks();
  require(io.write(io.owner, timer_global, 4, 5) && io.write(io.owner, timer_period, 4, 11) &&
              io.write(io.owner, timer_control, 4, 2U << 6),
          "Timer setup failed");
  if (change_period) {
    require(io.write(io.owner, uart_power, 4, 1U << 13), "UART setup failed");
    constexpr std::array midi{note_on};
    constexpr std::uint64_t uart_start = 100;
    constexpr std::uint64_t uart_byte_cycles = 30;
    board.queue_uart1_receive({.start = uart_start, .cycles_per_byte = uart_byte_cycles}, midi);
  }
}

struct TimerResult {
  armv5::State state;
  unsigned int grants;
  std::uint32_t counter;
};

TimerResult
run_timer(const armv5::NativeImage &image, TimerProgram code, bool grouped, bool change_period) {
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  configure_timer(board, change_period);
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  board.bind_core(core);
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = timer_counter;
  registers.r[8] = 6;
  registers.r[10] = uart_base;
  core.set_registers(registers);
  static_cast<void>(core.install(image, 0));
  unsigned int grants{};
  while (core.state().progress.base_cycles < horizon) {
    const auto now = core.state().progress.base_cycles;
    board.arm_boundary(now);
    const auto deadline = grouped ? board.next_arm_event_cycle() : board.next_event_cycle();
    if (!deadline) { throw std::runtime_error("The configured timer lost its next event"); }
    const auto until = std::min(*deadline, horizon);
    board.publish_arm_interval(now, until);
    const auto result = core.run_until(until, board.interrupt_lines());
    if (const auto &fault = board.fault(); fault && fault->cause) {
      std::rethrow_exception(fault->cause);
    }
    require(!board.fault() &&
                (result.execution == armv5::ExecutionState::ready ||
                 result.execution == armv5::ExecutionState::yielded) &&
                result.progress.instructions != 0,
            "Native ARM did not reach the timer readback frontier");
    ++grants;
  }
  board.arm_boundary(core.state().progress.base_cycles);
  std::uint32_t counter{};
  const auto io = board.callbacks();
  require(board.completed() == (change_period ? 10U : 7U) &&
              io.read(io.owner, timer_counter, 4, counter),
          "The grouped run changed the number of real timer accesses");
  return {.state = core.state(), .grants = grants, .counter = counter};
}

void compare_timer_grants(bool change_period) {
  auto code = timer_program(change_period);
  const std::array spans{armv5::CodeSpan{.address = entry, .bytes = code, .processor_modes = {}}};
  const std::array entries{entry};
  const std::array variants{armv5::CodeVariant{.id = 0, .spans = spans, .entries = entries}};
  const auto image = armv5::Core::compile({.identity = "auxclk-owner-proof",
                                           .variants = variants,
                                           .layouts = {},
                                           .transitions = {},
                                           .interrupt_vectors = {}},
                                          {});
  const auto scalar = run_timer(image, code, false, change_period);
  const auto grouped = run_timer(image, code, true, change_period);
  const auto &registers = grouped.state.registers.r;
  require(scalar.state == grouped.state && scalar.counter == grouped.counter && registers[2] == 1 &&
              registers[3] == 3 && registers[4] == (change_period ? 4U : 11U) &&
              registers[5] == (change_period ? 5U : 0U) &&
              registers[9] == (change_period ? note_on : 0U),
          "Timer deadlines changed ARM state, simultaneous readback or counter wrap");
  constexpr unsigned int compare_grants = 3;
  constexpr unsigned int reprogrammed_grants = 7;
  require(grouped.grants == scalar.grants &&
              grouped.grants == (change_period ? reprogrammed_grants : compare_grants),
          "ARM grants must end at compare, UART, write or requested execution boundaries");
}
}

int main() try {
  dense_register_joins();
  stable_status_grant();
  stable_status_execution();
  interrupt_after_code_transfer(Boundary::transfer);
  interrupt_after_code_transfer(Boundary::unit);
  for (const bool rewrite_period : {false, true}) { compare_timer_grants(rewrite_period); }
  for (auto route : {Route::irq, Route::fiq, Route::both}) { compare(route); }
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
