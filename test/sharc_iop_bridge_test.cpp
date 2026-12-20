// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <string>

namespace {

using lead_a1::AccessKind;
using lead_a1::SharcIopBridge;
using lead_a1::SharcIopState;
using lead_a1::SharcMemory;

constexpr std::uint32_t base = 0x80000;
constexpr std::uint32_t address = 0x2478;
constexpr std::uint32_t first_value = 0x11112222;
constexpr std::uint32_t second_value = 0x33334444;
constexpr std::uint32_t third_value = 0x55556666;
constexpr lead_a1::SharcIoMapping window{.first_word = address, .words = 4};

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("IOP expectation at line " + std::to_string(where.line()));
  }
}

template <typename Function> void rejected(const Function &action, const std::string &reason) {
  try {
    action();
  } catch (const std::exception &error) {
    if (std::string(error.what()).find(reason) != std::string::npos) { return; }
    throw std::runtime_error("Expected '" + reason + "', received '" + error.what() + "'");
  }
  throw std::runtime_error("Missing IOP rejection: " + reason);
}

// Owned transactional register bank. Counts are committed external effects,
// not scripted responses; injected faults occur after staging a real access.
struct RegisterState {
  std::array<std::uint32_t, 4> words{};
  unsigned int reads{};
  unsigned int writes{};
  bool operator==(const RegisterState &) const = default;
};

struct Registers final : lead_a1::MemoryDevice {
  RegisterState current;
  bool fail_read{};
  bool fail_write{};

  std::uint64_t read(lead_a1::MemoryAccess access) override {
    auto &state = working();
    ++state.reads;
    const auto value = state.words.at(access.address / 4);
    if (fail_read) { throw std::runtime_error("owned target read fault"); }
    return value;
  }

  void write(lead_a1::MemoryAccess access, std::uint64_t value) override {
    auto &state = working();
    ++state.writes;
    state.words.at(access.address / 4) = static_cast<std::uint32_t>(value);
    if (fail_write) { throw std::runtime_error("owned target write fault"); }
  }

  void begin_instruction() override {
    if (staged_) { throw std::logic_error("owned foreign target transaction"); }
    staged_ = current;
  }

  void commit_instruction() noexcept override {
    if (staged_) { current = *staged_; }
    staged_.reset();
  }

  void abort_instruction() noexcept override { staged_.reset(); }

  RegisterState &working() { return staged_ ? *staged_ : current; }

  std::optional<RegisterState> staged_;
};

void write_word(SharcMemory &memory, std::uint32_t word, std::uint32_t value) {
  memory.begin_instruction();
  try {
    memory.write({.address = word}, value);
    memory.commit_instruction();
  } catch (...) {
    memory.abort_instruction();
    throw;
  }
}

std::uint64_t read_word(SharcMemory &memory, std::uint32_t word) {
  memory.begin_instruction();
  try {
    const auto value = memory.read({.address = word});
    memory.commit_instruction();
    return value;
  } catch (...) {
    memory.abort_instruction();
    throw;
  }
}

struct Fixture {
  Registers target;
  SharcMemory peripheral;
  std::optional<SharcIopBridge> bridge;
  SharcMemory memory;

  explicit Fixture(SharcIopState saved = {}) {
    peripheral.map_io(window, target);
    bridge.emplace(memory, peripheral, window, saved);
    memory.map_io(window, bus());
    memory.set_pc(base);
  }

  SharcIopBridge &bus() {
    if (!bridge) { throw std::logic_error("Missing test bridge"); }
    return *bridge;
  }

  void issue(AccessKind operation, unsigned int cycles, std::uint32_t word = address) {
    bus().issue({.pc = base, .address = word, .operation = operation, .delivery_cycles = cycles});
  }

  void ticks(unsigned int count) {
    for (unsigned int index = 0; index < count; ++index) { bus().tick(); }
  }
};

void quiet_clocks_preserve_delivery_history() {
  const SharcIopState history{.clocks = 10, .last_write = 3, .last_read = 7};
  Fixture scalar(history);
  Fixture grouped(history);
  constexpr unsigned int quiet = 11;
  scalar.ticks(quiet);
  require(grouped.bus().advance_idle(quiet) && grouped.bus().snapshot() == scalar.bus().snapshot());
  require(grouped.target.current == scalar.target.current);

  constexpr unsigned int latency = 4;
  grouped.issue(AccessKind::write, latency);
  const auto ticket = grouped.bus().snapshot();
  require(!grouped.bus().advance_idle(quiet) && grouped.bus().snapshot() == ticket);
  write_word(grouped.memory, address, first_value);
  const auto posted = grouped.bus().snapshot();
  require(!grouped.bus().advance_idle(latency) && grouped.bus().snapshot() == posted);
  grouped.ticks(latency - 1);
  require(grouped.target.current.writes == 0);
  grouped.ticks(1);
  require(grouped.target.current.writes == 1 && grouped.target.current.words[0] == first_value);
  require(grouped.bus().advance_idle(quiet) &&
          grouped.bus().snapshot().last_write == history.clocks + quiet);
}

void posted_write_prefix_preserves_delivery_order() {
  Fixture scalar;
  Fixture grouped;
  constexpr unsigned int first_delay = 5;
  constexpr unsigned int second_delay = 4;
  constexpr unsigned int spacing = 2;
  for (auto *fixture : {&scalar, &grouped}) {
    fixture->issue(AccessKind::write, first_delay);
    require(fixture->bus().quiet_prefix(first_delay) == 0);
    write_word(fixture->memory, address, first_value);
  }
  scalar.ticks(spacing);
  require(grouped.bus().advance_before_delivery(spacing));
  require(grouped.bus().snapshot() == scalar.bus().snapshot());
  for (auto *fixture : {&scalar, &grouped}) {
    fixture->issue(AccessKind::write, second_delay, address + 1);
    write_word(fixture->memory, address + 1, second_value);
  }
  constexpr auto first_due = first_delay - spacing;
  const auto pending = grouped.bus().snapshot();
  require(grouped.bus().quiet_prefix(first_due) == first_due - 1 &&
          !grouped.bus().advance_before_delivery(first_due) && grouped.bus().snapshot() == pending);
  scalar.ticks(first_due - 1);
  require(grouped.bus().advance_before_delivery(first_due - 1) &&
          grouped.bus().snapshot() == scalar.bus().snapshot() &&
          grouped.target.current.writes == 0);
  for (auto *fixture : {&scalar, &grouped}) { fixture->ticks(1); }
  require(grouped.target.current.writes == 1 && grouped.target.current.words[0] == first_value &&
          !grouped.bus().advance_before_delivery(1));
  for (auto *fixture : {&scalar, &grouped}) { fixture->ticks(1); }
  require(grouped.bus().snapshot() == scalar.bus().snapshot() &&
          grouped.target.current == scalar.target.current && grouped.target.current.writes == 2 &&
          grouped.target.current.words[1] == second_value);
}

void waiting_read_prefix_leaves_capture_to_delivery() {
  constexpr unsigned int latency = 7;
  constexpr unsigned int prefix = latency - 1;
  Fixture scalar;
  Fixture grouped;
  for (auto *fixture : {&scalar, &grouped}) {
    fixture->target.current.words[0] = first_value;
    fixture->issue(AccessKind::read, latency);
  }
  scalar.ticks(prefix);
  require(grouped.bus().quiet_prefix(latency) == prefix &&
          grouped.bus().advance_before_delivery(prefix) &&
          grouped.bus().snapshot() == scalar.bus().snapshot());
  require(grouped.bus().waiting() && grouped.target.current.reads == 0 &&
          !grouped.bus().advance_before_delivery(1));
  for (auto *fixture : {&scalar, &grouped}) { fixture->bus().tick(address); }
  require(grouped.bus().snapshot() == scalar.bus().snapshot() &&
          grouped.target.current.reads == 0 && !grouped.bus().advance_before_delivery(1));
  for (auto *fixture : {&scalar, &grouped}) { fixture->bus().tick(); }
  require(grouped.bus().ready() && grouped.target.current.reads == 1 &&
          !grouped.bus().advance_before_delivery(1));
  require(read_word(grouped.memory, address) == first_value &&
          read_word(scalar.memory, address) == first_value &&
          grouped.bus().snapshot() == scalar.bus().snapshot());
}

void quiet_clock_overflow_and_transaction_refusal() {
  constexpr auto end = std::numeric_limits<std::uint64_t>::max();
  Fixture fixture({.clocks = end - 2});
  fixture.memory.begin_instruction();
  require(!fixture.bus().advance_idle(1));
  fixture.memory.abort_instruction();
  fixture.peripheral.begin_instruction();
  require(!fixture.bus().advance_idle(1));
  fixture.peripheral.abort_instruction();
  require(!fixture.bus().advance_idle(3) && fixture.bus().snapshot().clocks == end - 2);
  require(fixture.bus().advance_idle(2) && fixture.bus().snapshot().clocks == end);
  require(!fixture.bus().advance_idle(1) && fixture.bus().snapshot().clocks == end);
}

void jump_between_deliveries() {
  Fixture fixture;
  auto &iop = fixture.bus();
  constexpr auto idle = 1'000'000U;
  constexpr auto write_latency = 4U;
  constexpr auto read_latency = 7U;
  require(!iop.delivery_in());
  iop.advance_to_boundary(idle);
  require(iop.snapshot().clocks == idle);
  fixture.issue(AccessKind::write, write_latency);
  write_word(fixture.memory, address, first_value);
  fixture.issue(AccessKind::read, read_latency);
  const auto pending = iop.snapshot();
  require(iop.delivery_in() == write_latency);
  rejected([&] { iop.advance_to_boundary(write_latency + 1); }, "earlier delivery");
  require(iop.snapshot() == pending && fixture.target.current.writes == 0);

  iop.advance_to_boundary(write_latency);
  require(iop.snapshot().clocks == idle + write_latency && iop.delivery_in() == read_latency);
  require(fixture.target.current.writes == 1 && fixture.target.current.reads == 0);
  constexpr unsigned int held = 37;
  rejected([&] { iop.advance_to_boundary(read_latency + held, address + 1); }, "earlier delivery");
  iop.advance_to_boundary(read_latency + held, address);
  const auto delayed = iop.snapshot();
  require(delayed.read && delayed.read->held_cycles == held + 1);
  require(iop.delivery_in() == 1 && fixture.target.current.reads == 0);
  iop.advance_to_boundary(1);
  require(!iop.delivery_in() && iop.ready() && fixture.target.current.reads == 1);
  require(read_word(fixture.memory, address) == first_value);
}

void posted_write_and_no_ticket() {
  for (const unsigned int latency : {4U, 5U}) {
    Fixture fixture;
    rejected([&] { write_word(fixture.memory, address, first_value); }, "ready request");
    require(fixture.bus().snapshot() == SharcIopState{});
    fixture.issue(AccessKind::write, latency);
    require(fixture.bus().ready());
    write_word(fixture.memory, address, first_value);
    require(fixture.target.current.writes == 0);
    const auto posted = fixture.bus().snapshot();
    require(!fixture.bus().ready() && fixture.bus().snapshot() == posted);
    fixture.ticks(latency - 1);
    require(fixture.target.current.writes == 0);
    fixture.ticks(1);
    require(fixture.target.current.writes == 1 && fixture.target.current.words[0] == first_value);
    require(fixture.bus().state().write_count == 0);
  }
}

void pipelined_write_spacing() {
  Fixture fixture;
  fixture.issue(AccessKind::write, 5);
  write_word(fixture.memory, address, first_value);
  fixture.ticks(1);
  fixture.issue(AccessKind::write, 4, address + 1);
  const auto pending = fixture.bus().snapshot();
  require(!fixture.bus().ready());
  rejected([&] { write_word(fixture.memory, address + 1, second_value); }, "ready request");
  require(fixture.bus().snapshot() == pending);
  fixture.ticks(1);
  write_word(fixture.memory, address + 1, second_value); // Second posted at CCLK2, delivery6.
  fixture.ticks(1);
  fixture.issue(AccessKind::write, 5, address + 2);
  require(!fixture.bus().ready());
  fixture.ticks(1);
  write_word(fixture.memory, address + 2, third_value); // Third posted at CCLK4, delivery9.
  require(fixture.bus().state().write_count == 3 && fixture.target.current.writes == 0);
  fixture.ticks(1);
  require(fixture.target.current.writes == 1 && fixture.target.current.words[0] == first_value);
  fixture.ticks(1);
  require(fixture.target.current.writes == 2 && fixture.target.current.words[1] == second_value);
  fixture.ticks(2);
  require(fixture.target.current.writes == 2);
  fixture.ticks(1);
  require(fixture.target.current.writes == 3 && fixture.target.current.words[2] == third_value);
}

void read_capture_and_retry() {
  for (const unsigned int latency : {7U, 8U}) {
    Fixture fixture;
    fixture.target.current.words[0] = first_value;
    fixture.issue(AccessKind::read, latency);
    fixture.ticks(latency - 1);
    const auto waiting = fixture.bus().snapshot();
    rejected([&] { static_cast<void>(read_word(fixture.memory, address)); }, "ready request");
    require(fixture.bus().snapshot() == waiting);
    require(fixture.target.current.reads == 0);
    fixture.ticks(1);
    require(fixture.bus().ready() && fixture.target.current.reads == 1);
    fixture.target.current.words[0] = second_value;
    fixture.ticks(2);
    require(read_word(fixture.memory, address) == first_value);
    require(fixture.target.current.reads == 1 && !fixture.bus().state().request);
  }
}

void busy_target_holds_only_its_read_response() {
  Fixture fixture;
  fixture.issue(AccessKind::write, 4);
  write_word(fixture.memory, address, first_value);
  fixture.ticks(3);
  fixture.bus().tick(address);
  require(fixture.target.current.writes == 1);

  fixture.issue(AccessKind::read, 7);
  fixture.ticks(5);
  fixture.bus().tick(address);
  const auto before_deadline = fixture.bus().snapshot();
  require(before_deadline.read && before_deadline.read->held_cycles == 0);
  fixture.bus().tick(address);
  fixture.bus().tick(address);
  require(fixture.bus().waiting() && fixture.target.current.reads == 0);
  const auto held = fixture.bus().snapshot();
  require(held.clocks == 12 && held.read && held.read->started_at == 4 &&
          held.read->held_cycles == 2);

  Fixture restored(held);
  restored.target.current.words[0] = second_value;
  restored.bus().tick(address + 1);
  require(restored.bus().ready() && restored.bus().snapshot().last_read == 13);
  require(read_word(restored.memory, address) == second_value);
  require(restored.target.current.reads == 1);
}

void atomic_write_read_bounds() {
  for (const unsigned int write_cycles : {4U, 5U}) {
    for (const unsigned int read_cycles : {7U, 8U}) {
      Fixture fixture;
      fixture.issue(AccessKind::write, write_cycles);
      write_word(fixture.memory, address, first_value);
      fixture.ticks(1); // The first posted write consumes one core cycle.
      fixture.issue(AccessKind::read, read_cycles);
      fixture.ticks(write_cycles - 1);
      require(fixture.target.current.writes == 1 && fixture.target.current.reads == 0);
      fixture.ticks(read_cycles - 1);
      require(!fixture.bus().ready() && fixture.target.current.reads == 0);
      fixture.ticks(1);
      require(fixture.bus().state().clocks == write_cycles + read_cycles);
      require(fixture.bus().ready());
      require(read_word(fixture.memory, address) == first_value);
      require(fixture.target.current.reads == 1);
      const auto completed = fixture.bus().snapshot();
      rejected([&] { fixture.issue(AccessKind::read, 7); }, "eight core clocks");
      require(fixture.bus().snapshot() == completed);
      fixture.issue(AccessKind::read, 8);
      fixture.ticks(8);
      require(read_word(fixture.memory, address) == first_value &&
              fixture.target.current.reads == 2);
    }
  }
}

void delivery_failure_and_exact_retry() {
  for (const auto operation : {AccessKind::read, AccessKind::write}) {
    Fixture fixture;
    const unsigned int cycles = operation == AccessKind::read ? 7 : 4;
    fixture.target.current.words[0] = second_value;
    fixture.target.fail_read = true;
    fixture.target.fail_write = true;
    const auto external = fixture.target.current;
    fixture.issue(operation, cycles);
    if (operation == AccessKind::write) { write_word(fixture.memory, address, first_value); }
    fixture.ticks(cycles - 1);
    rejected([&] { fixture.bus().tick(); }, "pc=0x80000 word-address=0x2478 operation=");
    require(fixture.target.current == external && !fixture.peripheral.active());
    require(fixture.bus().state().clocks == cycles);
    const auto due = fixture.bus().snapshot();
    rejected([&] { fixture.bus().tick(); }, "retry required");
    rejected([&] { fixture.issue(operation, cycles); }, "still pending");
    require(fixture.bus().snapshot() == due);
    fixture.target.fail_read = false;
    fixture.target.fail_write = false;
    fixture.bus().retry_due();
    require(fixture.bus().state().clocks == cycles);
    if (operation == AccessKind::read) {
      require(read_word(fixture.memory, address) == second_value);
      require(fixture.target.current.reads == 1 && fixture.target.current.writes == 0);
    } else {
      require(fixture.target.current.writes == 1);
      require(fixture.target.current.words[0] == first_value);
    }
    rejected([&] { fixture.bus().retry_due(); }, "Missing due");
  }
}

void snapshots_preserve_external_effects() {
  Fixture original;
  original.issue(AccessKind::write, 5);
  write_word(original.memory, address, first_value);
  original.ticks(1);
  original.issue(AccessKind::read, 8);
  original.ticks(2);
  Fixture restored(original.bus().snapshot());
  restored.target.current = original.target.current;
  original.ticks(10);
  restored.ticks(10);
  require(original.bus().snapshot() == restored.bus().snapshot());
  require(original.target.current == restored.target.current);
  Fixture response(restored.bus().snapshot());
  response.target.current = restored.target.current;
  response.target.current.words[0] = third_value;
  require(read_word(response.memory, address) == first_value);
  require(response.target.current.reads == 1);
}

void invalid_requests_and_bindings() {
  Fixture fixture;
  const auto before = fixture.bus().snapshot();
  auto request = lead_a1::SharcIopIntent{
      .pc = base, .address = address, .operation = AccessKind::write, .delivery_cycles = 4};
  for (const unsigned int latency : {0U, 3U, 6U, 7U, 8U}) {
    request.delivery_cycles = latency;
    rejected([&] { fixture.bus().issue(request); }, "operation/latency");
  }
  request.delivery_cycles = 4;
  request.pc = 0x1000000;
  rejected([&] { fixture.bus().issue(request); }, "PC/address");
  request.pc = base;
  request.address = address - 1;
  rejected([&] { fixture.bus().issue(request); }, "PC/address");
  request.address = address;
  request.operation = AccessKind::fetch;
  rejected([&] { fixture.bus().issue(request); }, "operation/latency");
  require(fixture.bus().snapshot() == before);
  rejected([&] { const SharcIopBridge other(fixture.memory, fixture.memory, window); }, "binding");
  rejected([&] { const SharcIopBridge other(fixture.memory, fixture.peripheral, {}); }, "window");
  constexpr lead_a1::SharcIoMapping core_window{.first_word = 0x30000, .words = 1};
  rejected([&] { const SharcIopBridge other(fixture.memory, fixture.peripheral, core_window); },
           "window");
}

void invalid_snapshots() {
  Fixture fixture;
  auto state = fixture.bus().snapshot();
  const auto invalid = [&] {
    const SharcIopBridge other(fixture.memory, fixture.peripheral, window, state);
  };
  state.write_count = 5;
  rejected(invalid, "queue/history");
  state = {};
  state.last_read = 1;
  rejected(invalid, "queue/history");
  state = {};
  state.clocks = 3;
  state.last_write = 0;
  rejected(invalid, "completed write history");
  state = {};
  state.read = lead_a1::SharcIopRead{};
  rejected(invalid, "Orphan");
  state = {};
  state.write_count = 1;
  rejected(invalid, "continuity");
  fixture.issue(AccessKind::write, 4);
  write_word(fixture.memory, address, first_value);
  state = fixture.bus().snapshot();
  state.last_write = std::nullopt;
  rejected(invalid, "last posted write");
  state = fixture.bus().snapshot();
  state.clocks = 5;
  rejected(invalid, "posted write timing");
  state = {};
  state.clocks = std::numeric_limits<std::uint64_t>::max();
  Fixture overflow(state);
  rejected([&] { overflow.issue(AccessKind::read, 7); }, "timeline overflow");
  rejected([&] { overflow.bus().tick(); }, "core-clock overflow");
}

void transaction_and_callback_guards() {
  Fixture fixture;
  fixture.issue(AccessKind::write, 4);
  const auto before = fixture.bus().snapshot();
  fixture.memory.set_pc(base);
  fixture.memory.begin_instruction();
  fixture.memory.write({.address = address}, first_value);
  rejected([&] { fixture.bus().begin_instruction(); }, "Nested");
  rejected([&] { fixture.bus().tick(); }, "active transaction");
  rejected([&] { static_cast<void>(fixture.bus().snapshot()); }, "active transaction");
  rejected([&] { fixture.issue(AccessKind::read, 7); }, "active transaction");
  fixture.memory.abort_instruction();
  require(fixture.bus().snapshot() == before && fixture.target.current.writes == 0);
  fixture.memory.set_pc(base + 1);
  fixture.memory.begin_instruction();
  rejected([&] { fixture.memory.write({.address = address}, first_value); }, "ready request");
  fixture.memory.abort_instruction();
  fixture.memory.set_pc(base);
  fixture.memory.begin_instruction();
  rejected([&] { static_cast<void>(fixture.memory.read({.address = address})); }, "ready request");
  rejected([&] { fixture.bus().write({.size = 2}, 0); }, "bound32-bit");
  rejected([&] { fixture.bus().write({.address = 1, .size = 4}, 0); }, "bound32-bit");
  constexpr std::uint64_t oversized = 0x100000000;
  rejected([&] { fixture.bus().write({.size = 4}, oversized); }, "Oversized");
  fixture.memory.abort_instruction();
  require(fixture.bus().snapshot() == before);
  fixture.peripheral.begin_instruction();
  rejected([&] { fixture.bus().tick(); }, "active transaction");
  rejected([&] { write_word(fixture.memory, address, first_value); }, "Nested");
  require(fixture.peripheral.active() && fixture.bus().state() == before);
  fixture.peripheral.abort_instruction();
  write_word(fixture.memory, address, first_value);
  fixture.ticks(4);
  require(fixture.target.current.words[0] == first_value && fixture.target.current.writes == 1);
}

void malformed_read_snapshots() {
  Fixture fixture;
  fixture.issue(AccessKind::read, 7);
  const auto started = fixture.bus().snapshot();
  auto state = started;
  const auto invalid = [&] {
    const SharcIopBridge other(fixture.memory, fixture.peripheral, window, state);
  };
  state.request.reset();
  rejected(invalid, "Orphan");
  state = started;
  state.read.reset();
  rejected(invalid, "pairing");
  state = started;
  state.read = lead_a1::SharcIopRead{.started_at = 1};
  rejected(invalid, "response timing");
  state = started;
  state.read = lead_a1::SharcIopRead{};
  rejected(invalid, "waiting read");
  state = started;
  state.read = lead_a1::SharcIopRead{.started_at = 0, .response = 0};
  rejected(invalid, "response timing");
  state = started;
  state.clocks = 8;
  rejected(invalid, "response timing");
  state = started;
  state.read = lead_a1::SharcIopRead{.started_at = 0, .held_cycles = 1};
  rejected(invalid, "response timing");
  state = started;
  state.clocks = 3;
  state.last_read = 2;
  rejected(invalid, "response timing");
  fixture.ticks(7);
  const auto response = fixture.bus().snapshot();
  state = response;
  state.last_read = 6;
  rejected(invalid, "completion history");
  state = response;
  state.read = lead_a1::SharcIopRead{.started_at = 7};
  rejected(invalid, "back-to-back read timing");
  Fixture zero(response);
  require(read_word(zero.memory, address) == 0 && zero.target.current.reads == 0);
}

constexpr std::uint32_t dpi_address = 0x1c10;
constexpr lead_a1::SharcIoMapping bridge_span{.first_word = 0x1c00, .words = 0x900};
constexpr lead_a1::SharcIoMapping sru_window{.first_word = 0x2400, .words = 0x100};
constexpr lead_a1::SharcIoMapping dpi_window{.first_word = 0x1c00, .words = 0x100};

struct PortFixture {
  Registers sru_target;
  Registers dpi_target;
  SharcMemory peripheral;
  std::optional<SharcIopBridge> bridge;
  std::optional<lead_a1::SharcIopPort> sru;
  std::optional<lead_a1::SharcIopPort> dpi;
  SharcMemory memory;

  explicit PortFixture(SharcIopState saved = {}) {
    peripheral.map_io(window, sru_target);
    peripheral.map_io({.first_word = dpi_address, .words = 4}, dpi_target);
    auto &bound = bridge.emplace(memory, peripheral, bridge_span, saved);
    memory.map_io(sru_window, sru.emplace(bound, sru_window));
    memory.map_io(dpi_window, dpi.emplace(bound, dpi_window));
    memory.set_pc(base);
  }

  SharcIopBridge &bus() {
    if (!bridge) { throw std::logic_error("Missing port fixture bridge"); }
    return *bridge;
  }

  void issue(AccessKind operation, unsigned int cycles, std::uint32_t word) {
    bus().issue({.pc = base, .address = word, .operation = operation, .delivery_cycles = cycles});
  }

  void ticks(unsigned int count) {
    for (unsigned int cycle = 0; cycle < count; ++cycle) { bus().tick(); }
  }
};

void disjoint_ports_share_pipeline_and_snapshot() {
  PortFixture fixture;
  fixture.issue(AccessKind::write, 5, address);
  write_word(fixture.memory, address, first_value);
  fixture.ticks(1);
  fixture.issue(AccessKind::write, 4, dpi_address);
  require(!fixture.bus().ready());
  fixture.ticks(1);
  write_word(fixture.memory, dpi_address, second_value);
  fixture.ticks(1);
  fixture.issue(AccessKind::read, 8, address);
  const auto saved = fixture.bus().snapshot();
  require(saved.clocks == 3 && saved.write_count == 2);
  PortFixture restored(saved);
  fixture.ticks(2);
  require(fixture.sru_target.current.writes == 1 && fixture.dpi_target.current.writes == 0);
  fixture.ticks(1);
  require(fixture.dpi_target.current.writes == 1 && fixture.sru_target.current.reads == 0);
  fixture.ticks(7);
  require(!fixture.bus().ready());
  fixture.ticks(1);
  restored.ticks(11);
  require(fixture.bus().snapshot() == restored.bus().snapshot());
  require(read_word(fixture.memory, address) == first_value);
  require(read_word(restored.memory, address) == first_value);
  require(fixture.sru_target.current == restored.sru_target.current);
  require(fixture.dpi_target.current == restored.dpi_target.current);
  require(fixture.dpi_target.current.words[0] == second_value);
}

void disjoint_port_response_and_transaction_ownership() {
  PortFixture fixture;
  fixture.dpi_target.current.words[0] = third_value;
  fixture.issue(AccessKind::read, 8, dpi_address);
  fixture.ticks(8);
  const auto response = fixture.bus().snapshot();
  fixture.memory.set_pc(base);
  fixture.memory.begin_instruction();
  rejected([&] { static_cast<void>(fixture.memory.read({.address = address})); }, "ready request");
  fixture.memory.abort_instruction();
  require(fixture.bus().snapshot() == response && fixture.dpi_target.current.reads == 1);
  require(read_word(fixture.memory, dpi_address) == third_value);
  require(fixture.dpi_target.current.reads == 1);
  fixture.issue(AccessKind::write, 4, address);
  const auto ticket = fixture.bus().snapshot();
  fixture.memory.set_pc(base);
  fixture.memory.begin_instruction();
  fixture.memory.write({.address = address}, first_value);
  rejected([&] { static_cast<void>(fixture.memory.read({.address = dpi_address})); }, "Nested");
  fixture.memory.abort_instruction();
  require(fixture.bus().snapshot() == ticket && fixture.sru_target.current.writes == 0);
  write_word(fixture.memory, address, first_value);
  fixture.ticks(4);
  require(fixture.sru_target.current.writes == 1 &&
          fixture.sru_target.current.words[0] == first_value);
}

void invalid_port_windows_and_offsets() {
  PortFixture fixture;
  auto &bus = fixture.bus();
  rejected([&] { const lead_a1::SharcIopPort port(bus, {}); }, "outside its bridge");
  constexpr lead_a1::SharcIoMapping before{.first_word = 0x1bff, .words = 1};
  constexpr lead_a1::SharcIoMapping after{.first_word = 0x2500, .words = 1};
  constexpr lead_a1::SharcIoMapping crossing{.first_word = 0x24ff, .words = 2};
  constexpr lead_a1::SharcIoMapping huge{.first_word = 0xffffffff, .words = 1};
  for (const auto mapping : {before, after, crossing, huge}) {
    rejected([&] { const lead_a1::SharcIopPort port(bus, mapping); }, "outside its bridge");
  }
  lead_a1::SharcIopPort view(bus, sru_window);
  rejected([&] { static_cast<void>(view.read({.address = 1, .size = 4})); }, "aligned32-bit");
  rejected([&] { static_cast<void>(view.read({.size = 2})); }, "aligned32-bit");
  constexpr std::uint32_t end_offset = 0x400;
  rejected([&] { view.write({.address = end_offset, .size = 4}, 0); }, "within its window");
  require(bus.snapshot() == SharcIopState{});
  fixture.memory.begin_instruction();
  rejected([&] { const lead_a1::SharcIopPort port(bus, sru_window); }, "active transaction");
  fixture.memory.abort_instruction();
}

}

int main() try {
  quiet_clocks_preserve_delivery_history();
  posted_write_prefix_preserves_delivery_order();
  waiting_read_prefix_leaves_capture_to_delivery();
  quiet_clock_overflow_and_transaction_refusal();
  jump_between_deliveries();
  posted_write_and_no_ticket();
  pipelined_write_spacing();
  read_capture_and_retry();
  busy_target_holds_only_its_read_response();
  atomic_write_read_bounds();
  delivery_failure_and_exact_retry();
  snapshots_preserve_external_effects();
  invalid_requests_and_bindings();
  invalid_snapshots();
  transaction_and_callback_guards();
  malformed_read_snapshots();
  disjoint_ports_share_pipeline_and_snapshot();
  disjoint_port_response_and_transaction_ownership();
  invalid_port_windows_and_offsets();
  std::cout << "IOP posted writes, real read capture, bounded timing and rollback pass\n";
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
