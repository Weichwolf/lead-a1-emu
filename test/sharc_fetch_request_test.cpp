// SPDX-License-Identifier: GPL-3.0-only
#include "common/memory.hpp"
#include "sharc/core/sharc.hpp"
#include "sharc/memory/sharc_memory.hpp"
#include "sharc/memory/sharc_memory_bus.hpp"
#include "sharc/peripherals/sharc_control.hpp"
#include "sharc/pipeline/sharc_fetch.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <string>

namespace {

constexpr std::uint32_t base = 0xc0000;
constexpr std::uint32_t target = base + 16;
constexpr std::uint32_t full32 = 0xffffffff;
constexpr std::uint32_t tag_bits = 0xffffff;
constexpr std::uint32_t controls = 0x80010;
constexpr std::uint32_t cache_disabled = 0x10;
constexpr std::uint32_t cache_frozen = 0x80000;
constexpr std::uint32_t irpten = 0x1000;
constexpr std::uint32_t boot_reset = 0x8c004;
constexpr std::uint64_t expected_r7 = 42;
constexpr std::uint64_t full40 = 0xffffffffff;
constexpr std::uint64_t full48 = 0xffffffffffff;
constexpr std::uint64_t move42 = 0x0f070000002a;
constexpr std::uint64_t move7 = 0x0f0700000007;
constexpr std::uint64_t increment = 0x013e00029000;
constexpr std::uint64_t jump_eq = 0x060000000000;
constexpr std::uint64_t idle = 0x008000000000;
constexpr std::uint64_t load_m0 = 0x0f2000000001;
constexpr std::uint64_t store = 0x543e80800000;
constexpr std::uint64_t do_four = 0x0c0004000001;
using Bus = lead_a1::SharcFetchBus;

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("Instruction RAM request expectation at line " +
                             std::to_string(where.line()));
  }
}

template <typename Action> void rejected(const Action &action, const std::string &reason) {
  try {
    action();
  } catch (const std::exception &error) {
    if (std::string(error.what()).find(reason) != std::string::npos) { return; }
    throw std::runtime_error("Expected " + reason + ": " + error.what());
  }
  throw std::runtime_error("Missing instruction request rejection: " + reason);
}

lead_a1::SharcFetchState sequenced(std::uint32_t next = base) {
  lead_a1::SharcFetchState state;
  state.flow = lead_a1::SharcFetchFlow{.next = next};
  return state;
}

void code(lead_a1::SharcMemory &memory, std::uint32_t pc, std::uint64_t opcode) {
  memory.write({.address = pc, .width = lead_a1::SharcWidth::wide48}, opcode);
}

void map_program(lead_a1::SharcMemory &memory) {
  constexpr unsigned int cells = 128;
  memory.map({.bank = 2, .halfwords = cells, .name = "owned request/read distinction"});
  for (unsigned int index = 0; index < 16; ++index) { code(memory, base + index, 0); }
}

void request(const lead_a1::SharcFetch &fetch,
             const lead_a1::Sharc &cpu,
             std::optional<std::uint32_t> expected,
             Bus bus = Bus::available) {
  const auto core = cpu.state();
  const auto pipeline = fetch.state();
  const auto access = fetch.instruction_ram_request(cpu, bus);
  require(access.has_value() == expected.has_value());
  if (access && expected) {
    require(access->address == *expected && access->width == lead_a1::SharcWidth::wide48);
  }
  require(cpu.state() == core && fetch.state() == pipeline);
}

void actual_request_without_read() {
  lead_a1::SharcMemory memory;
  lead_a1::SharcControl control(true);
  lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base), &control);
  lead_a1::SharcFetch fetch(memory, sequenced());
  request(fetch, cpu, {});
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(cpu, Bus::pm_data)); },
           "PM request requires an Address-stage PM instruction");
  require(fetch.advance_sequenced(cpu).address_accepted);
  const auto controller = control.snapshot();
  request(fetch, cpu, base); // No mapped instruction RAM: this must only request it.
  require(control.snapshot() == controller && !memory.active());
  const auto before = fetch.state();
  rejected([&] { static_cast<void>(fetch.advance_sequenced(cpu)); },
           "Unmapped SHARC physical RAM/ROM cell");
  require(fetch.state() == before);
  map_program(memory);
  code(memory, base, move42);
  request(fetch, cpu, base);
  require(fetch.advance_sequenced(cpu).address_accepted);
  code(memory, base, move7); // A later real write cannot change captured F2 data.
  for (unsigned int clock = 0; clock < 3; ++clock) {
    request(fetch, cpu, base + 1 + clock);
    require(fetch.advance_sequenced(cpu).address_accepted);
  }
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(cpu)); }, "retired Execute");
  require(cpu.step(fetch).opcode == move42 && cpu.state().pc == base + 1 &&
          cpu.state().data[0][7] ==
              (lead_a1::SharcKnown40{.value = expected_r7 << 8, .known = full40}));
}

void cache_and_input_bus_sources() {
  for (const bool forwarding : {false, true}) {
    lead_a1::SharcMemory memory; // Neither cache source may access RAM.
    auto initial = lead_a1::Sharc::reset_reference_214xx(base);
    initial.cache.valid.value = 1;
    initial.cache.addresses[0] = {.value = base, .known = tag_bits};
    initial.cache.instructions[0] = forwarding
                                        ? lead_a1::SharcKnown64{}
                                        : lead_a1::SharcKnown64{.value = move42, .known = full48};
    lead_a1::Sharc cpu(memory, initial);
    lead_a1::SharcFetchState state;
    state.fetch1 = base;
    state.lookup = lead_a1::SharcFetchLookup{.mode = {.known = controls}, .entry = 0, .hit = true};
    if (forwarding) {
      state.fetch2 = lead_a1::SharcFetchWord{.address = base, .opcode = move7};
      state.fill = lead_a1::SharcFetchFill{.mode = {.known = controls}, .entry = 0};
    }
    lead_a1::SharcFetch fetch(memory, state);
    request(fetch, cpu, {});
    const auto event = fetch.advance(cpu, {});
    const auto word = fetch.state().fetch2;
    require(word && word->address == base && word->opcode == (forwarding ? move7 : move42) &&
            event.forwarded == forwarding);
  }
}

void cache_wait_and_metadata_failure() {
  lead_a1::SharcMemory memory;
  lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base));
  lead_a1::SharcFetchState state;
  state.fetch1 = base;
  state.lookup = lead_a1::SharcFetchLookup{.mode = {.known = controls}, .wait = true};
  lead_a1::SharcFetch fetch(memory, state);
  request(fetch, cpu, {});
  require(fetch.advance(cpu, {}).stalled);
  request(fetch, cpu, base);
  auto invalid = cpu.state();
  invalid.cache.addresses[0].value = target;
  const lead_a1::Sharc mismatched(memory, invalid);
  const auto held = fetch.state();
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(mismatched)); },
           "cache tag changed/unknown");
  require(fetch.state() == held && !memory.active());
}

void pending_mode_hold() {
  lead_a1::SharcMemory memory;
  auto initial = lead_a1::Sharc::reset_reference_214xx(base);
  initial.system[2] = {.value = irpten, .known = full32};
  initial.pending[2] = initial.system[2];
  lead_a1::Sharc cpu(memory, initial);
  auto state = sequenced(base + 1);
  state.fetch1 = base;
  lead_a1::SharcFetch fetch(memory, state);
  request(fetch, cpu, {});
  require(fetch.advance_sequenced(cpu).control_stall);
  request(fetch, cpu, base);
}

void condition_hold_and_real_older_retirement() {
  lead_a1::SharcMemory memory;
  auto initial = lead_a1::Sharc::reset_reference_214xx(base);
  initial.data[0][0] = {.value = 10U << 8, .known = full40};
  lead_a1::Sharc cpu(memory, initial);
  auto state = sequenced(base + 4);
  state.fetch1 = base + 3;
  state.decode = lead_a1::SharcFetchWord{.address = base + 1, .opcode = jump_eq | target};
  state.address = lead_a1::SharcFetchWord{.address = base, .opcode = increment, .pm_data = false};
  lead_a1::SharcFetch fetch(memory, state);
  request(fetch, cpu, {});
  require(fetch.advance_sequenced(cpu).control_stall);
  require(cpu.step(fetch).opcode == increment && cpu.state().pc == base + 1 &&
          cpu.state().data[0][0] == (lead_a1::SharcKnown40{.value = 11U << 8, .known = full40}));
  request(fetch, cpu, base + 3);
}

void dag_hold_retains_the_real_request() {
  lead_a1::SharcMemory memory;
  auto initial = lead_a1::Sharc::reset_reference_214xx(base);
  constexpr std::uint32_t destination = 0x80000;
  initial.dag[0][0][2] = {.value = destination, .known = full32};
  lead_a1::Sharc cpu(memory, initial);
  auto state = sequenced(base + 3);
  state.fetch1 = base + 2;
  state.fetch2 = lead_a1::SharcFetchWord{.address = base + 1, .opcode = store};
  state.decode = lead_a1::SharcFetchWord{.address = base, .opcode = load_m0};
  lead_a1::SharcFetch fetch(memory, state);
  for (unsigned int clock = 0; clock < 2; ++clock) {
    request(fetch, cpu, {});
    require(fetch.advance_sequenced(cpu).dag_stall);
  }
  require(cpu.step(fetch).opcode == load_m0 &&
          cpu.state().dag[0][1][0] == (lead_a1::SharcKnown32{.value = 1, .known = full32}));
  request(fetch, cpu, base + 2);
}

void loop_startup_request_table() {
  lead_a1::SharcMemory memory;
  map_program(memory);
  code(memory, base, do_four);
  code(memory, base + 1, increment);
  auto initial = lead_a1::Sharc::reset_reference_214xx(base);
  initial.data[0][0] = {.value = 10U << 8, .known = full40};
  lead_a1::Sharc cpu(memory, initial);
  lead_a1::SharcFetch fetch(memory, sequenced());
  // PGR4-61/62 Table4-18, including the single setup hold and real tail.
  const std::array<std::optional<std::uint32_t>, 11> expected{{{},
                                                               base,
                                                               base + 1,
                                                               base + 2,
                                                               base + 3,
                                                               {},
                                                               base + 1,
                                                               base + 2,
                                                               base + 3,
                                                               base + 4,
                                                               base + 5}};
  for (unsigned int clock = 0; clock < expected.size(); ++clock) {
    request(fetch, cpu, expected[clock]);
    require(fetch.advance_sequenced(cpu).loop_stall == (clock == 5));
    if (fetch.state().execute) { static_cast<void>(cpu.step(fetch)); }
  }
  require(cpu.state().pc == base + 3 && cpu.state().depth == 0 && !cpu.state().count_loop &&
          cpu.state().data[0][0] == (lead_a1::SharcKnown40{.value = 14U << 8, .known = full40}));
}

void deferred_and_uncached_modes() {
  for (const std::uint32_t mode : {cache_disabled, cache_frozen, cache_disabled | cache_frozen}) {
    lead_a1::SharcMemory memory;
    auto initial = lead_a1::Sharc::reset_reference_214xx(base);
    initial.system[4].value |= mode;
    initial.effective[4] = initial.system[4];
    const lead_a1::Sharc cpu(memory, initial);
    lead_a1::SharcFetchState state;
    state.fetch1 = base;
    state.lookup = lead_a1::SharcFetchLookup{.mode = {.value = mode, .known = controls}};
    const lead_a1::SharcFetch fetch(memory, state);
    request(fetch, cpu, base);
  }
  lead_a1::SharcMemory memory;
  const lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base));
  lead_a1::SharcFetchState state;
  state.fetch1 = base + 1;
  state.pending_fetch2 = base;
  const lead_a1::SharcFetch pending(memory, state);
  rejected([&] { static_cast<void>(pending.instruction_ram_request(cpu)); },
           "F2 memory response must arrive");
  state.lookup = lead_a1::SharcFetchLookup{.mode = {.known = controls}, .wait = true};
  const lead_a1::SharcFetch partial(memory, state);
  request(partial, cpu, {});
}

void held_and_foreign_contexts() {
  lead_a1::SharcMemory memory;
  lead_a1::Sharc cpu(memory, lead_a1::Sharc::spi_slave_boot_reference_214xx());
  const lead_a1::SharcFetch fetch(memory, sequenced(boot_reset));
  request(fetch, cpu, {});
  static_cast<void>(cpu.step_boot_input());
  request(fetch, cpu, {});
  lead_a1::SharcMemory foreign;
  const lead_a1::Sharc other(foreign, lead_a1::Sharc::reset_reference_214xx(base));
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(other)); }, "idle bound core");
  memory.begin_instruction();
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(cpu)); }, "idle bound core");
  require(memory.active());
  memory.abort_instruction();
  rejected([&] { static_cast<void>(fetch.instruction_ram_request(cpu, Bus::block_conflict)); },
           "instruction request bus input");
  constexpr std::uint32_t visa = 0x180000;
  const lead_a1::Sharc visa_cpu(memory, lead_a1::Sharc::reset_reference_214xx(visa));
  const lead_a1::SharcFetch visa_fetch(memory, sequenced(visa));
  rejected([&] { static_cast<void>(visa_fetch.instruction_ram_request(visa_cpu)); },
           "VISA instruction RAM request not qualified");
  map_program(memory);
  code(memory, base, idle);
  lead_a1::Sharc sleeping(memory, lead_a1::Sharc::reset_reference_214xx(base));
  static_cast<void>(sleeping.step());
  const lead_a1::SharcFetch held(memory, sequenced(base + 1));
  request(held, sleeping, {});
}

std::optional<lead_a1::SharcFetchDataAccess> operand(const lead_a1::SharcFetch &fetch,
                                                     const lead_a1::Sharc &cpu) {
  const auto core = cpu.state();
  const auto pipeline = fetch.state();
  const auto result = fetch.data_ram_request(cpu);
  require(cpu.state() == core && fetch.state() == pipeline);
  return result;
}

void direct_data_requests_without_data_reads() {
  constexpr std::uint32_t normal = 0x80010;
  constexpr std::uint32_t short_word = 0x180010;

  struct Case {
    std::uint64_t opcode;
    std::uint32_t address;
    lead_a1::SharcWidth width;
    bool program;
    bool write;
  };

  const std::array<Case, 8> cases{{
      {.opcode = 0x100000080010,
       .address = normal,
       .width = lead_a1::SharcWidth::normal32,
       .program = false,
       .write = false},
      {.opcode = 0x110000080010,
       .address = normal,
       .width = lead_a1::SharcWidth::normal32,
       .program = false,
       .write = true},
      {.opcode = 0x120000080010,
       .address = normal,
       .width = lead_a1::SharcWidth::normal32,
       .program = true,
       .write = false},
      {.opcode = 0x130000080010,
       .address = normal,
       .width = lead_a1::SharcWidth::normal32,
       .program = true,
       .write = true},
      {.opcode = 0x126b00080010,
       .address = normal,
       .width = lead_a1::SharcWidth::wide48,
       .program = true,
       .write = false},
      {.opcode = 0x136b00080010,
       .address = normal,
       .width = lead_a1::SharcWidth::wide48,
       .program = true,
       .write = true},
      {.opcode = 0x100000180010,
       .address = short_word,
       .width = lead_a1::SharcWidth::short16,
       .program = false,
       .write = false},
      {.opcode = 0x110000180010,
       .address = short_word,
       .width = lead_a1::SharcWidth::short16,
       .program = false,
       .write = true},
  }};
  for (const auto &example : cases) {
    lead_a1::SharcMemory memory; // No RAM or source store data is supplied.
    lead_a1::SharcControl control(true);
    const lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base), &control);
    auto state = sequenced(base + 3);
    state.address = lead_a1::SharcFetchWord{
        .address = base, .opcode = example.opcode, .pm_data = example.program};
    const lead_a1::SharcFetch fetch(memory, state);
    const auto before = control.snapshot();
    const auto access = operand(fetch, cpu);
    require(access && access->pc == base && access->access.address == example.address &&
            access->access.width == example.width && access->program == example.program &&
            access->operation ==
                (example.write ? lead_a1::AccessKind::write : lead_a1::AccessKind::read) &&
            control.snapshot() == before && !memory.active());
  }
}

void extended_and_captured_data_requests() {
  constexpr std::uint32_t normal = 0x80010;
  constexpr std::uint32_t extended = 0x200;
  lead_a1::SharcMemory memory;
  const lead_a1::SharcControl reset_control(true);
  auto controller = reset_control.snapshot();
  controller.control |= extended;
  controller.effective |= extended;
  auto control = lead_a1::SharcControl::from_snapshot(controller);
  const lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base), &control);
  for (const bool write : {false, true}) {
    auto state = sequenced(base + 3);
    constexpr std::uint64_t read = 0x100000080010;
    constexpr std::uint64_t write_bit = std::uint64_t{1} << 40;
    state.address = lead_a1::SharcFetchWord{
        .address = base, .opcode = read | (write ? write_bit : 0), .pm_data = false};
    const lead_a1::SharcFetch fetch(memory, state);
    const auto access = operand(fetch, cpu);
    require(access && access->access.address == normal &&
            access->access.width ==
                (write ? lead_a1::SharcWidth::wide48 : lead_a1::SharcWidth::extended40));
  }
  auto state = sequenced(base + 3);
  state.address = lead_a1::SharcFetchWord{
      .address = base,
      .opcode = store,
      .pm_data = false,
      .dag = lead_a1::SharcDagAddress{.before = normal,
                                      .modifier = 1,
                                      .address = normal,
                                      .after = normal + 1,
                                      .index = 2,
                                      .width = lead_a1::SharcWidth::extended40,
                                      .post = true}};
  const lead_a1::SharcFetch captured(memory, state);
  const auto access = operand(captured, cpu);
  require(access && access->access.address == normal &&
          access->access.width == lead_a1::SharcWidth::wide48 && !access->program &&
          access->operation == lead_a1::AccessKind::write);
}

void internal_operands_and_unknown_forms() {
  constexpr std::uint64_t bit_test = 0x148a00000800;
  constexpr std::uint64_t pmctl_read = 0x100000002000;
  constexpr std::uint64_t spi_write = 0x110000001081;
  constexpr std::uint64_t flush = 0x170200000000;
  const std::array<std::uint64_t, 7> examples{
      0, increment, move42, bit_test, pmctl_read, spi_write, flush};
  lead_a1::SharcMemory memory;
  const lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base));
  for (const auto opcode : examples) {
    auto state = sequenced(base + 3);
    state.address = lead_a1::SharcFetchWord{.address = base, .opcode = opcode, .pm_data = false};
    const lead_a1::SharcFetch fetch(memory, state);
    require(!operand(fetch, cpu));
  }
  auto state = sequenced(base + 3);
  state.address = lead_a1::SharcFetchWord{.address = base, .opcode = full48, .pm_data = false};
  const lead_a1::SharcFetch unknown(memory, state);
  rejected([&] { static_cast<void>(unknown.data_ram_request(cpu)); }, "encoding not qualified");
  constexpr std::uint64_t read = 0x100000080010;
  state.address = lead_a1::SharcFetchWord{.address = base, .opcode = read, .pm_data = false};
  const lead_a1::SharcFetch unbound_width(memory, state);
  rejected([&] { static_cast<void>(unbound_width.data_ram_request(cpu)); },
           "SYSCTL width reference");
}

void ram_denial_preserves_pending_accesses() {
  constexpr std::uint32_t other_block = 0x80000;
  constexpr std::uint32_t destination = base + 8;
  constexpr std::uint64_t value = 0x12345678;
  constexpr std::uint64_t load = 0x1000000c0008; // R0 = DM(0xc0008).
  constexpr auto io = lead_a1::SharcMemoryMaster::io0;
  const lead_a1::SharcMemoryRequest dma{
      .access = {.address = destination}, .kind = lead_a1::AccessKind::write, .value = value};
  for (const bool data_collision : {false, true}) {
    lead_a1::SharcMemory memory;
    map_program(memory);
    code(memory, base, data_collision ? load : move42);
    lead_a1::SharcControl control(true);
    lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(base), &control);
    lead_a1::SharcFetch fetch(memory, sequenced());
    for (unsigned int clock = 0; clock < 4; ++clock) {
      require(fetch.advance_sequenced(cpu).address_accepted);
    }
    const auto before = fetch.state();
    const auto core = cpu.state();
    rejected([&] { fetch.wait_ram(cpu, {.address = other_block}); }, "same-block CPU request");
    require(fetch.state() == before && cpu.state() == core);
    lead_a1::SharcMemoryBus arbiter(memory, lead_a1::SharcPeripheralPhase::active);
    arbiter.request(io, dma);
    arbiter.advance();
    require(arbiter.grant(io) == dma && arbiter.execute(io) == value);
    fetch.wait_ram(cpu, dma.access);
    auto expected = before;
    if (data_collision) {
      require(fetch.state() == before && cpu.state() == core);
      require(fetch.advance_sequenced(cpu).address_accepted);
    } else {
      expected.execute = before.address;
      expected.address.reset();
      require(fetch.state() == expected && cpu.state() == core);
    }
    static_cast<void>(cpu.step(fetch));
    require(cpu.state().pc == base + 1);
    if (data_collision) {
      require(cpu.state().data[0][0].value == (value << 8));
    } else {
      require(cpu.state().data[0][7].value == (expected_r7 << 8));
      request(fetch, cpu, before.fetch1);
    }
  }
}

}

int main() try {
  actual_request_without_read();
  cache_and_input_bus_sources();
  cache_wait_and_metadata_failure();
  pending_mode_hold();
  condition_hold_and_real_older_retirement();
  dag_hold_retains_the_real_request();
  loop_startup_request_table();
  deferred_and_uncached_modes();
  held_and_foreign_contexts();
  direct_data_requests_without_data_reads();
  extended_and_captured_data_requests();
  internal_operands_and_unknown_forms();
  ram_denial_preserves_pending_accesses();
  std::cout << "Actual instruction RAM intent, held/cache sources and unchanged owners pass\n";
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
