// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/board/sharc_dma_fabric.hpp"
#include "vi/dsp/board/sharc_playback_dma.hpp"
#include "vi/dsp/memory/sharc_dma_arbiter.hpp"
#include "vi/dsp/memory/sharc_iop_bridge.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/dsp/memory/sharc_memory_bus.hpp"
#include "vi/dsp/peripherals/sharc_boot.hpp"
#include "vi/dsp/peripherals/sharc_control.hpp"
#include "vi/dsp/peripherals/sharc_dai_interrupt.hpp"
#include "vi/dsp/peripherals/sharc_pdap.hpp"
#include "vi/dsp/peripherals/sharc_power.hpp"
#include "vi/dsp/peripherals/sharc_spi.hpp"
#include "vi/dsp/peripherals/sharc_sport.hpp"
#include "vi/dsp/peripherals/sharc_sport_dma.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {
using Group = lead_a1::SharcDmaGroup;
using Channel = lead_a1::SharcSportChannel;
using Bus = lead_a1::SharcMemoryMaster;
constexpr std::uint32_t pdap_data = 0x78563412;
constexpr std::uint32_t spi_data = 0x12345678;
constexpr std::uint32_t sport_data = 0x96;
constexpr std::uint32_t sport_address = 0x80010;
constexpr std::uint32_t pdap_address = 0x80020;
constexpr std::uint32_t spi_address = 0x80030;
constexpr std::uint32_t completed_boot_index = 0x92180;
constexpr std::uint32_t rotating_dma_control = 0x84;
constexpr unsigned int internal_tcb_clocks = 26;
constexpr lead_a1::MemoryAccess control_word{.size = 4};
constexpr lead_a1::MemoryAccess dai_rising{.address = 4, .size = 4};
constexpr lead_a1::MemoryAccess dai_priority{.address = 0x10, .size = 4};
constexpr lead_a1::MemoryAccess dai_high{.address = 0x20, .size = 4};
constexpr lead_a1::MemoryAccess dai_low{.address = 0x24, .size = 4};
constexpr lead_a1::MemoryAccess dai_shadow_low{.address = 0x34, .size = 4};
constexpr std::uint32_t idp0_event = 0x400;
constexpr std::uint32_t idp1_event = 0x800;

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("DMA fabric expectation line " + std::to_string(where.line()));
  }
}

template <typename Function> void rejected(const Function &action, const std::string &reason) {
  try {
    action();
  } catch (const std::exception &error) {
    if (std::string(error.what()).find(reason) != std::string::npos) { return; }
    throw;
  }
  throw std::runtime_error("Missing DMA fabric rejection: " + reason);
}

template <typename T> T must(const std::optional<T> &value) {
  if (!value) { throw std::runtime_error("Missing DMA fabric value"); }
  return *value;
}

struct Fixture {
  lead_a1::SharcControl control{true};
  lead_a1::SharcPower power;
  lead_a1::SharcDaiInterrupt dai_interrupt{power};
  lead_a1::SharcMemory memory;
  lead_a1::SharcSpi spi{lead_a1::SharcBootState{.clock = true, .next_word = completed_boot_index}};
  lead_a1::SharcPdap pdap;
  std::array<std::optional<lead_a1::SharcSport>, 8> sports;
  std::optional<lead_a1::SharcDmaFabric> fabric;

  explicit Fixture(lead_a1::SharcPdapState initial = {}) : pdap(power, memory, initial) {
    constexpr unsigned int cells = 256;
    memory.map({.bank = 0, .halfwords = cells, .name = "owned DMA fabric RAM"});
    for (unsigned int port = 0; port < sports.size(); ++port) {
      sports[port].emplace(power, memory, port);
    }
  }

  lead_a1::SharcSport &sport(unsigned int index) {
    auto &port = sports[index];
    if (!port) { throw std::runtime_error("Missing owned SPORT"); }
    return *port;
  }

  void bind(lead_a1::SharcDmaFabricState initial = {}, bool bind_dai = false) {
    std::array<lead_a1::SharcSport *, 8> ports{};
    for (unsigned int index = 0; index < ports.size(); ++index) { ports[index] = &sport(index); }
    fabric.emplace(control, memory, spi, pdap, ports, initial, bind_dai ? &dai_interrupt : nullptr);
  }

  lead_a1::SharcDmaFabric &owner() {
    if (!fabric) { throw std::runtime_error("Missing owned DMA fabric"); }
    return *fabric;
  }

  void pdap_ready(unsigned int words, std::uint32_t address = pdap_address) {
    constexpr unsigned int count_offset = 32;
    pdap.dma_write({.address = 0, .size = 4}, address);
    pdap.dma_write({.address = 64, .size = 4}, 1);
    pdap.dma_write({.address = count_offset * 4, .size = 4}, words);
    constexpr std::uint32_t configuration = 0x800ff000;
    constexpr std::uint32_t channels = 0x101;
    constexpr std::uint32_t global = 0xa0;
    pdap.write({.address = 4, .size = 4}, configuration);
    pdap.write({.address = 8, .size = 4}, channels);
    pdap.write(control_word, global);
    pdap.advance_sclk(1);
    constexpr std::array<std::uint32_t, 4> bytes{0x12, 0x34, 0x56, 0x78};
    constexpr std::uint32_t pins = 0xfffff;
    for (unsigned int index = 0; index < words; ++index) {
      for (const auto byte : bytes) {
        pdap.observe(lead_a1::SharcPdapPort::dai, {.clock = false});
        pdap.observe(lead_a1::SharcPdapPort::dai,
                     {.clock = true, .hold = false, .data = byte << 12, .known = pins});
      }
    }
  }

  void spi_ready() {
    spi.write(control_word, spi_address);
    spi.write({.address = 8, .size = 4}, 1);
    spi.observe(memory, {.selected = true, .clock = true, .mosi = {}});
    constexpr unsigned int bits = 32;
    for (unsigned int bit = 0; bit < bits; ++bit) {
      spi.observe(memory, {.selected = true, .clock = false, .mosi = {}});
      spi.observe(memory, {.selected = true, .clock = true, .mosi = ((spi_data >> bit) & 1) != 0});
    }
  }

  void sport_ready() {
    auto &port = sport(1); // HWR3-39: SPORT1A is ordinal0 in the highest group.
    auto &dma = port.dma(Channel::a);
    dma.write(control_word, sport_address);
    dma.write({.address = 4, .size = 4}, 1);
    dma.write({.address = 8, .size = 4}, 1);
    constexpr std::uint32_t rx8_dma = 0x00063071;
    lead_a1::SharcSportLines lines{.clock = false, .frame = false};
    port.observe(lines);
    port.write(control_word, rx8_dma);
    port.advance_sclk(3);
    lines.frame = true;
    port.observe(lines);
    for (const auto bit : std::string_view("10010110")) {
      lines.clock = true;
      lines.data[0] = bit == '1';
      port.observe(lines);
      lines.clock = false;
      lines.data[0].reset();
      port.observe(lines);
    }
  }

  void pair_ticks() {
    owner().deliver_event();
    owner().deliver_event();
  }

  void write_chain(std::uint32_t top, std::uint32_t index) {
    memory.write({.address = top}, index);
    memory.write({.address = top - 1}, 1);
    memory.write({.address = top - 2}, 1);
    memory.write({.address = top - 3}, 0);
  }
};

void queue_chain(lead_a1::SharcSport &sport, std::uint32_t top) {
  auto &dma = sport.dma(Channel::a);
  dma.write({.address = 12, .size = 4}, top);
  dma.configure({.enabled = true, .chained = true});
}

Group selected(Fixture &f) {
  return must(f.owner().snapshot().arbiter.transfer).candidate.group;
}

void bind_playback(Fixture &fixture,
                   bool rotating = false,
                   lead_a1::SharcPeripheralPhase phase = lead_a1::SharcPeripheralPhase::active) {
  if (rotating) {
    fixture.control.write(control_word, rotating_dma_control);
    fixture.control.advance_internal_clocks(1);
    fixture.control.advance_half_pclk(4);
  }
  const std::array ports{
      &fixture.sport(0), &fixture.sport(1), &fixture.sport(2), &fixture.sport(3)};
  const lead_a1::SharcDmaFabricState initial{.memory_bus = {.next_phase = phase},
                                             .arbiter = {.heads = 1, .mode = rotating}};
  fixture.fabric.emplace(fixture.control,
                         fixture.memory,
                         fixture.spi,
                         fixture.pdap,
                         ports,
                         initial,
                         &fixture.dai_interrupt);
}

std::uint32_t scheduled_address(const lead_a1::SharcPlaybackDma &dma, unsigned clock) {
  const auto *request = dma.access_at(clock);
  if (request == nullptr) { throw std::runtime_error("Missing scheduled playback grant"); }
  return request->access.address;
}

void playback_priority_and_bus_phase() {
  constexpr std::uint32_t address_b = 0x80018;
  for (const auto rotating : {false, true}) {
    Fixture f;
    f.sport_ready();
    auto &other = f.sport(1).dma(Channel::b);
    other.write(control_word, address_b);
    other.write({.address = 4, .size = 4}, 1);
    other.write({.address = 8, .size = 4}, 1);
    other.configure({.enabled = true});
    other.receive_word(spi_data);
    f.pdap_ready(1);
    f.dai_interrupt.write(dai_rising, idp0_event);
    bind_playback(f, rotating, lead_a1::SharcPeripheralPhase::gap);
    lead_a1::SharcPlaybackDma dma(f.owner());
    require(dma.deadline() == 0 && dma.access_at(0) == nullptr);
    dma.advance(0);
    require(dma.deadline() == 3 && scheduled_address(dma, 3) == sport_address &&
            dma.access_at(2) == nullptr);
    dma.advance(3);
    require(f.memory.read({.address = sport_address}) == sport_data &&
            scheduled_address(dma, 5) == (rotating ? pdap_address : address_b));
    dma.advance(5);
    require(scheduled_address(dma, 7) == (rotating ? address_b : pdap_address));
    require(f.dai_interrupt.read(dai_shadow_low) == (rotating ? idp0_event : 0U));
    dma.advance(7);
    require(dma.deadline() == lead_a1::SharcPlaybackDma::never &&
            f.memory.read({.address = address_b}) == spi_data &&
            f.memory.read({.address = pdap_address}) == pdap_data &&
            f.dai_interrupt.read(dai_low) == idp0_event &&
            f.owner().memory_bus().state().clocks == 8);
  }
}

void playback_chain() {
  Fixture f;
  constexpr std::uint32_t descriptor = 0x80044;
  f.write_chain(descriptor, sport_address);
  queue_chain(f.sport(1), descriptor);
  f.pdap_ready(1);
  bind_playback(f);
  lead_a1::SharcPlaybackDma dma(f.owner());
  dma.advance(0);
  auto &channel = f.sport(1).dma(Channel::a);
  for (unsigned index = 0; index < 4; ++index) {
    const auto clock = 2 + (4 * index);
    require(dma.deadline() == clock && scheduled_address(dma, clock) == descriptor - index);
    dma.advance(clock);
    require(channel.locks_iop_buses() && must(channel.snapshot().load).received == index + 1);
  }
  require(dma.deadline() == internal_tcb_clocks && dma.access_at(internal_tcb_clocks) == nullptr);
  dma.advance(internal_tcb_clocks);
  require(!channel.locks_iop_buses() && channel.snapshot().index == sport_address &&
          channel.snapshot().active);
  constexpr auto next = internal_tcb_clocks + 2;
  require(scheduled_address(dma, next) == pdap_address);
  dma.advance(next);
  require(f.memory.read({.address = pdap_address}) == pdap_data);
}

void playback_failure_and_repair() {
  Fixture f;
  constexpr std::uint32_t missing = 0x80100;
  bind_playback(f);
  lead_a1::SharcPlaybackDma dma(f.owner());
  require(dma.deadline() == lead_a1::SharcPlaybackDma::never);
  f.pdap_ready(1, missing);
  f.dai_interrupt.write(dai_rising, idp0_event);
  dma.external(8);
  require(dma.deadline() == 8);
  dma.advance(8);
  const auto receiver = f.pdap.snapshot();
  rejected([&] { dma.advance(10); }, "word-address=0x80100");
  const auto held = f.owner().memory_bus().state();
  require(held.clocks == 11 && held.granted[0].has_value() && f.pdap.snapshot() == receiver &&
          scheduled_address(dma, 10) == missing && f.dai_interrupt.read(dai_shadow_low) == 0);
  rejected([&] { dma.advance(11); }, "Missed playback");
  require(f.owner().memory_bus().state() == held);
  constexpr unsigned int repaired_cell = 0x200;
  f.memory.map({.bank = 0,
                .first_halfword = repaired_cell,
                .halfwords = 2,
                .name = "owned playback repair"});
  dma.advance(10);
  require(f.memory.read({.address = missing}) == pdap_data &&
          f.dai_interrupt.read(dai_low) == idp0_event &&
          !f.owner().memory_bus().state().granted[0] &&
          f.owner().memory_bus().state().clocks == 11);
  f.control.write(control_word, rotating_dma_control);
  f.control.advance_internal_clocks(1);
  rejected([&] { dma.external(11); }, "SYSCTL");
}

void playback_refuses_unsettled_bus() {
  Fixture f;
  bind_playback(f);
  f.owner().memory_bus().request(Bus::dm, {.access = {.address = sport_address}});
  rejected([&] { static_cast<void>(lead_a1::SharcPlaybackDma(f.owner())); }, "outstanding DMA");
  f.bind();
  rejected([&] { static_cast<void>(lead_a1::SharcPlaybackDma(f.owner())); }, "settled IOD0");
}

void real_producers_and_mode_changes_order() {
  for (const bool rotating : {false, true}) {
    Fixture f;
    f.pdap_ready(2);
    f.spi_ready();
    f.sport_ready();
    if (rotating) {
      f.control.write(control_word, rotating_dma_control);
      f.control.advance_internal_clocks(1);
      f.control.advance_half_pclk(4);
    }
    lead_a1::SharcDmaFabricState initial;
    initial.arbiter.mode = rotating;
    initial.arbiter.heads = 1; // Explicit owned cyclic pointer reference.
    f.bind(initial);
    f.owner().deliver_event();
    require(selected(f) == Group::sport01);
    f.pair_ticks();
    require(f.memory.read({.address = sport_address}) == sport_data &&
            f.sport(1).interrupt_request() && selected(f) == Group::idp &&
            f.pdap.interrupts().dma == 0 && !f.spi.interrupt_request());
    f.pair_ticks();
    require(f.memory.read({.address = pdap_address}) == pdap_data &&
            f.pdap.snapshot().dma[0].remaining == 1 &&
            selected(f) == (rotating ? Group::spi : Group::idp));
    f.pair_ticks();
    require(selected(f) == (rotating ? Group::idp : Group::spi));
    require(f.pdap.interrupts().dma == (rotating ? 0 : 1) && f.spi.interrupt_request() == rotating);
    f.pair_ticks();
    require(!f.owner().snapshot().arbiter.transfer &&
            f.memory.read({.address = pdap_address + 1}) == pdap_data &&
            f.memory.read({.address = spi_address}) == spi_data && f.pdap.interrupts().dma == 1 &&
            f.spi.interrupt_request());
  }
}

void failure_and_independent_owner_repair() {
  Fixture f;
  constexpr std::uint32_t missing = 0x80100;
  f.pdap_ready(1, missing);
  f.dai_interrupt.write(dai_rising, idp0_event);
  f.bind({}, true);
  f.owner().deliver_event();
  f.owner().deliver_event();
  const auto receiver = f.pdap.snapshot();
  rejected([&] { f.owner().deliver_event(); }, "word-address=0x80100");
  const auto held = f.owner().snapshot();
  require(f.pdap.snapshot() == receiver && held.memory_bus.clocks == 3 &&
          held.memory_bus.granted[0].has_value() && must(held.arbiter.transfer).submitted &&
          must(held.arbiter.transfer).remaining_half_pclk == 0 &&
          held.memory_bus.granted[0] == must(held.arbiter.transfer).candidate.request &&
          !f.owner().local_grant() && f.pdap.interrupts().dma == 0 &&
          f.dai_interrupt.read(dai_shadow_low) == 0);
  const auto control = f.control.snapshot();
  rejected([&] { f.owner().deliver_event(); }, "retry/consume");
  require(f.owner().snapshot() == held && f.control.snapshot() == control);
  Fixture restored(receiver);
  restored.dai_interrupt.write(dai_rising, idp0_event);
  restored.bind(held, true);
  constexpr unsigned int repaired_cell = 0x200;
  restored.memory.map({.bank = 0,
                       .first_halfword = repaired_cell,
                       .halfwords = 2,
                       .name = "owned repaired DMA fabric RAM"});
  restored.owner().retry();
  require(restored.memory.read({.address = missing}) == pdap_data &&
          restored.dai_interrupt.read(dai_low) == idp0_event &&
          restored.dai_interrupt.read(dai_shadow_low) == 0 && restored.pdap.interrupts().dma == 0 &&
          !restored.owner().snapshot().arbiter.transfer &&
          restored.owner().snapshot().memory_bus.clocks == 3 && f.owner().snapshot() == held);
}

void dai_latch_requires_the_final_grant() {
  Fixture f;
  f.pdap_ready(2);
  f.dai_interrupt.write(dai_rising, idp0_event);
  f.bind({}, true);
  f.owner().deliver_event();
  f.pair_ticks();
  require(f.memory.read({.address = pdap_address}) == pdap_data &&
          f.dai_interrupt.read(dai_shadow_low) == 0);
  f.owner().deliver_event();
  require(f.dai_interrupt.read(dai_shadow_low) == 0);
  f.owner().deliver_event();
  require(f.memory.read({.address = pdap_address + 1}) == pdap_data &&
          f.pdap.interrupts().dma == 0 && f.dai_interrupt.read(dai_rising) == idp0_event &&
          f.dai_interrupt.read(dai_shadow_low) == idp0_event);

  constexpr lead_a1::SharcIoMapping mapping{.first_word = 0x2480, .words = 14};
  constexpr std::uint32_t latch_word = 0x2489;
  constexpr std::uint32_t pc = 0x8c034;
  constexpr unsigned int read_clocks = 8;
  lead_a1::SharcMemory peripheral;
  lead_a1::SharcIopBridge bridge(f.memory, peripheral, mapping);
  lead_a1::SharcIopPort port(bridge, mapping);
  peripheral.map_io(mapping, f.dai_interrupt);
  f.memory.map_io(mapping, port);
  f.memory.set_pc(pc);
  bridge.issue({.pc = pc,
                .address = latch_word,
                .operation = lead_a1::AccessKind::read,
                .delivery_cycles = read_clocks});
  for (unsigned int clock = 1; clock < read_clocks; ++clock) {
    bridge.tick();
    require(!bridge.ready() && f.dai_interrupt.read(dai_shadow_low) == idp0_event);
  }
  bridge.tick();
  require(bridge.ready() && f.dai_interrupt.read(dai_shadow_low) == 0);
  f.memory.begin_instruction();
  const auto latched = f.memory.read({.address = latch_word});
  f.memory.commit_instruction();
  require(latched == idp0_event && f.dai_interrupt.read(dai_low) == 0);
}

void dai_event_masks_and_latch_clear_order() {
  Fixture f;
  auto &dai = f.dai_interrupt;
  dai.write(control_word, idp0_event);
  dai.complete_idp_dma(1);
  dai.write(dai_rising, idp0_event | idp1_event);
  dai.write(dai_priority, idp1_event);
  require(dai.read(dai_low) == 0 && dai.read(dai_high) == 0);
  dai.complete_idp_dma(3);
  require(dai.read(dai_rising) == (idp0_event | idp1_event) && dai.read(dai_high) == idp1_event);
  dai.begin_instruction();
  require(dai.read(dai_low) == idp0_event);
  dai.abort_instruction();
  require(dai.read(dai_shadow_low) == idp0_event && dai.read(dai_high) == 0);

  dai.begin_instruction();
  dai.complete_idp_dma(1);
  require(dai.read(dai_low) == idp0_event);
  dai.commit_instruction();
  require(dai.read(dai_low) == idp0_event && dai.read(dai_shadow_low) == 0);
  dai.begin_instruction();
  dai.complete_idp_dma(1);
  dai.abort_instruction();
  require(dai.read(dai_low) == idp0_event);

  rejected([&] { dai.write(dai_low, 0); }, "read-only");
  rejected([&] { static_cast<void>(dai.read({.address = 8, .size = 4})); }, "Unmapped");
  rejected([&] { static_cast<void>(dai.read({.address = 4, .size = 2})); }, "width");
}

void tcb_owns_both_buses_until_publication() {
  Fixture f;
  constexpr std::uint32_t first = 0x80044;
  constexpr std::uint32_t second = 0x80054;
  constexpr std::uint32_t first_index = 0x80065;
  constexpr std::uint32_t second_index = 0x80066;
  constexpr std::uint32_t other_bank = 0xa0000;
  const lead_a1::SharcMemoryRequest external{.access = {.address = other_bank}};
  f.memory.map({.bank = 1, .halfwords = 2, .name = "owned independent DMA bank"});
  f.memory.write({.address = other_bank}, 0);
  f.write_chain(first, first_index);
  f.write_chain(second, second_index);
  queue_chain(f.sport(0), second);
  queue_chain(f.sport(1), first);
  f.spi_ready();
  f.bind();
  f.owner().deliver_event();
  const auto &one = f.sport(1).dma(Channel::a);
  const auto &zero = f.sport(0).dma(Channel::a);
  require(must(f.owner().snapshot().chain).first.channel == 0);
  auto &bus = f.owner().memory_bus();
  bus.request(Bus::io1, external);
  for (unsigned int age = 1; age <= internal_tcb_clocks; ++age) {
    if (age == 2) { bus.request(Bus::dm, external); }
    f.sport(0).advance_cclk(1);
    f.sport(1).advance_cclk(1);
    f.owner().deliver_event();
    require(!bus.grant(Bus::io1) && bus.state().pending[1] == external && bus.state().io1_held);
    if (age == 2) {
      const lead_a1::SharcMemoryBus restored(f.memory, bus.state());
      require(restored.grant(Bus::dm) == external && bus.execute(Bus::dm) == 0);
    }
    require(must(zero.snapshot().load).elapsed_cclk == 0 && !f.spi.interrupt_request());
    if (age == internal_tcb_clocks) { break; }
    const auto load = must(one.snapshot().load);
    const auto reads = age < 2 ? 0U : std::min(((age - 2) / 4) + 1, 4U);
    require(load.received == reads && load.elapsed_cclk == age && !one.snapshot().active);
  }
  require(one.snapshot().index == first_index && one.snapshot().remaining == 1 &&
          !one.snapshot().load);
  require(must(f.owner().snapshot().chain).first.channel == 2);
  for (unsigned int age = 0; age < internal_tcb_clocks; ++age) {
    f.owner().deliver_event();
    require(!bus.grant(Bus::io1) && !f.spi.interrupt_request());
  }
  require(zero.snapshot().index == second_index && zero.snapshot().remaining == 1 &&
          !f.owner().snapshot().chain && selected(f) == Group::spi);
  f.pair_ticks();
  require(bus.grant(Bus::io1) == external && bus.execute(Bus::io1) == 0 &&
          f.spi.interrupt_request() && f.memory.read({.address = spi_address}) == spi_data);
}

void tcb_waits_for_an_already_launched_iod1_carry() {
  Fixture f;
  constexpr std::uint32_t top = 0x80044;
  constexpr std::uint32_t index = 0x80065;
  const lead_a1::SharcMemoryRequest external{.access = {.address = spi_address}};
  f.spi_ready();
  f.bind();
  f.owner().deliver_event();
  f.owner().deliver_event();
  f.write_chain(top, index);
  queue_chain(f.sport(0), top);
  auto &bus = f.owner().memory_bus();
  bus.request(Bus::io1, external);
  f.owner().deliver_event();
  require(bus.state().carried[1] && !bus.grant(Bus::io1) && f.owner().snapshot().chain);
  require(f.owner().quiet_prefix(32) == 0 && !f.owner().advance_idle(1));
  f.owner().deliver_event();
  require(bus.grant(Bus::io1) == external && bus.execute(Bus::io1) == spi_data);
  require(must(f.sport(0).dma(Channel::a).snapshot().load).elapsed_cclk == 0);
  f.owner().deliver_event();
  require(bus.state().io1_held &&
          must(f.sport(0).dma(Channel::a).snapshot().load).elapsed_cclk == 1);
}

void local_descriptor_reads_in_order() {
  constexpr std::uint32_t top = 0x80044;
  constexpr std::uint32_t target = 0x80065;
  Fixture f;
  f.write_chain(top, target);
  queue_chain(f.sport(0), top);
  f.bind();
  auto &owner = f.owner();
  require(!must(owner.local_grant()).word);
  owner.deliver_event();
  for (unsigned age = 0; age < internal_tcb_clocks; ++age) {
    const auto before = owner.snapshot();
    const auto next = must(owner.local_grant());
    const auto read = age < 2 ? 0U : 1U + ((age - 2) / 4);
    if (read < 4) {
      const auto word = must(next.word);
      require(word.access.address == top - read && word.kind == lead_a1::AccessKind::read);
    } else {
      require(!next.word);
    }
    require(owner.snapshot() == before);
    owner.deliver_event();
  }
  const auto loaded = f.sport(0).dma(Channel::a).snapshot();
  require(!loaded.load && loaded.index == target && loaded.remaining == 1);
}

void dma_windows_end_at_launch_reads_and_publication() {
  Fixture f;
  constexpr std::uint32_t top = 0x80044;
  constexpr std::uint32_t target = 0x80065;
  constexpr std::uint64_t long_window = 256;
  constexpr std::uint64_t read_gap = 3;
  constexpr std::uint64_t final_wait = 11;
  const lead_a1::SharcMemoryRequest external{.access = {.address = spi_address}};
  f.memory.write(external.access, spi_data);
  f.write_chain(top, target);
  queue_chain(f.sport(0), top);
  f.bind();
  require(f.owner().quiet_prefix(long_window) == 0);
  f.owner().deliver_event();
  auto &bus = f.owner().memory_bus();
  bus.request(Bus::io1, external);
  const auto selected = f.owner().snapshot();
  require(!f.owner().local_grant());
  require(f.owner().quiet_prefix(long_window) == 1 && !f.owner().advance_idle(2));
  require(f.owner().snapshot() == selected);
  require(f.owner().advance_idle(1));
  const auto &dma = f.sport(0).dma(Channel::a);
  require(must(f.owner().snapshot().arbiter.transfer).remaining_half_pclk == 1);
  require(must(dma.snapshot().load).elapsed_cclk == 1 && bus.state().io1_held);
  for (const unsigned int reads : {1U, 2U, 3U, 4U}) {
    require(f.owner().quiet_prefix(long_window) == 0);
    f.owner().deliver_event();
    const auto load = must(dma.snapshot().load);
    require(load.received == reads && load.elapsed_cclk == 2 + (4 * (reads - 1)));
    const auto expected = reads == 4 ? final_wait : read_gap;
    require(f.owner().quiet_prefix(long_window) == expected &&
            !f.owner().advance_idle(expected + 1));
    require(f.owner().advance_idle(expected) && bus.state().io1_held &&
            bus.state().pending[1] == external && !bus.grant(Bus::io1));
    require(must(dma.snapshot().load).received == reads);
  }
  require(must(dma.snapshot().load).elapsed_cclk == internal_tcb_clocks - 1);
  f.owner().deliver_event();
  const auto completed = dma.snapshot();
  require(!completed.load && completed.index == target && completed.active &&
          !completed.interrupt_pending);
  require(!f.owner().snapshot().chain && !bus.grant(Bus::io1));
  require(f.owner().quiet_prefix(long_window) == 1 && f.owner().advance_idle(1));
  require(!bus.state().io1_held && f.owner().quiet_prefix(long_window) == 0);
  f.owner().deliver_event();
  require(bus.grant(Bus::io1) == external && bus.execute(Bus::io1) == spi_data);
}

void failed_tcb_word_restores_and_retries_without_time() {
  Fixture f;
  constexpr std::uint32_t top = 0x80103;
  constexpr std::uint32_t index = 0x80065;
  constexpr unsigned int descriptor_cell = 0x200;
  f.memory.map({.bank = 0,
                .first_halfword = descriptor_cell + 6,
                .halfwords = 2,
                .name = "owned TCB index only"});
  f.memory.write({.address = top}, index);
  queue_chain(f.sport(0), top);
  f.bind();
  for (unsigned int tick = 0; tick < 6; ++tick) { f.owner().deliver_event(); }
  rejected([&] { f.owner().deliver_event(); }, "word-address=0x80102");
  const auto failed = f.owner().snapshot();
  const auto sport = f.sport(0).snapshot();
  require(must(sport.dma[0].load).received == 1 && must(sport.dma[0].load).elapsed_cclk == 6 &&
          failed.memory_bus.granted[0].has_value() && failed.memory_bus.clocks == 7);
  rejected([&] { f.owner().deliver_event(); }, "retry/consume");
  require(f.owner().snapshot() == failed && f.sport(0).snapshot() == sport);

  Fixture restored;
  restored.sports[0].emplace(restored.power, restored.memory, 0, sport);
  restored.memory.map(
      {.bank = 0, .first_halfword = descriptor_cell, .halfwords = 8, .name = "owned repaired TCB"});
  restored.write_chain(top, index);
  auto malformed = failed;
  auto wrong_chain = must(malformed.chain);
  wrong_chain.first.request.access.address = top + 1;
  malformed.chain = wrong_chain;
  rejected([&] { restored.bind(malformed); }, "no matching chain load");
  restored.bind(failed);
  restored.owner().retry();
  const auto load = must(restored.sport(0).dma(Channel::a).snapshot().load);
  require(load.received == 2 && load.elapsed_cclk == 6 &&
          restored.owner().snapshot().memory_bus.clocks == 7);
  for (auto age = load.elapsed_cclk; age < internal_tcb_clocks; ++age) {
    restored.owner().deliver_event();
  }
  const auto complete = restored.sport(0).dma(Channel::a).snapshot();
  require(complete.active && complete.index == index && complete.count == 1 &&
          !restored.owner().snapshot().chain);
}

void malformed_bus_owner_pair() {
  Fixture f;
  lead_a1::SharcDmaFabricState missing;
  missing.arbiter.transfer =
      lead_a1::SharcDmaTransfer{.candidate = {.group = Group::idp,
                                              .request = {.access = {.address = pdap_address},
                                                          .kind = lead_a1::AccessKind::write,
                                                          .value = pdap_data}},
                                .remaining_half_pclk = 0,
                                .submitted = true};
  rejected([&] { f.bind(missing); }, "no matching submitted request");
}

void first_two_sport_pairs_can_own_the_fabric() {
  Fixture f;
  const std::array ports{&f.sport(0), &f.sport(1), &f.sport(2), &f.sport(3)};
  f.fabric.emplace(f.control, f.memory, f.spi, f.pdap, ports, lead_a1::SharcDmaFabricState{});
  f.owner().deliver_event();
  require(f.owner().snapshot().memory_bus.clocks == 1);

  auto initial = f.owner().snapshot();
  initial.arbiter.transfer = lead_a1::SharcDmaTransfer{
      .candidate = {.group = Group::sport45, .request = {.access = {.address = sport_address}}}};
  rejected([&] { f.fabric.emplace(f.control, f.memory, f.spi, f.pdap, ports, initial); },
           "unbound producer");
}

void sport_launch_on_active_phase() {
  using Phase = lead_a1::SharcPeripheralPhase;
  for (const bool compete : {false, true}) {
    Fixture f;
    f.sport_ready();
    f.bind();
    auto &owner = f.owner();
    auto &bus = owner.memory_bus();
    require(!must(owner.local_grant()).word);
    owner.deliver_event();
    const auto request = must(must(owner.local_grant()).word);
    require(request.access.address == sport_address && request.kind == lead_a1::AccessKind::write &&
            request.value == sport_data && owner.quiet_prefix(8) == 1);
    require(owner.advance_idle(1) && bus.state().next_phase == Phase::active &&
            !bus.grant(Bus::io0) && !f.sport(1).interrupt_request());
    if (compete) {
      bus.request(Bus::io1, {.access = {.address = sport_address}});
      require(!owner.local_grant());
    }
    owner.deliver_event();
    const auto after = owner.snapshot();
    require(after.memory_bus.clocks == 3 && after.memory_bus.next_phase == Phase::gap &&
            !after.memory_bus.io1_held && !after.memory_bus.pending[0] &&
            !after.memory_bus.granted[0] && !after.arbiter.transfer &&
            (compete ? !owner.local_grant() : !must(owner.local_grant()).word) &&
            f.sport(1).interrupt_request() &&
            f.memory.read({.address = sport_address}) == sport_data);
    require(after.memory_bus.pending[1].has_value() == compete &&
            after.memory_bus.carried[1] == compete && !bus.grant(Bus::io1));
    if (compete) {
      owner.deliver_event();
      require(bus.state().clocks == 4 && bus.grant(Bus::io1) &&
              bus.execute(Bus::io1) == sport_data);
    }
  }
}

void queued_word_waits_for_sram() {
  Fixture f;
  f.sport_ready();
  lead_a1::SharcDmaFabricState initial;
  initial.memory_bus.next_phase = lead_a1::SharcPeripheralPhase::gap;
  f.bind(initial);
  f.owner().deliver_event();
  require(selected(f) == Group::sport01);
  const auto selected_word = f.owner().snapshot();
  require(f.owner().quiet_prefix(8) == 2 && !f.owner().advance_idle(3));
  require(f.owner().snapshot() == selected_word);
  require(f.owner().advance_idle(2));
  const auto queued = f.owner().snapshot();
  require(must(queued.arbiter.transfer).submitted && queued.memory_bus.pending[0] &&
          !queued.memory_bus.granted[0] && !f.sport(1).interrupt_request());
  require(f.owner().quiet_prefix(8) == 0);
  f.owner().deliver_event();
  require(f.memory.read({.address = sport_address}) == sport_data &&
          f.sport(1).interrupt_request() && !f.owner().snapshot().arbiter.transfer);
}

void second_lane_owns_the_only_request() {
  Fixture f;
  lead_a1::SharcDmaFabricState initial;
  initial.arbiter.mode = false;
  f.bind(initial);
  auto &lane = f.sport(1).dma(Channel::b);
  lane.begin_instruction();
  require(f.owner().quiet_prefix(8) == 0);
  rejected([&] { static_cast<void>(lane.request()); }, "during active instruction");
  lane.abort_instruction();
  lane.write(control_word, sport_address);
  lane.write({.address = 4, .size = 4}, 1);
  lane.write({.address = 8, .size = 4}, 1);
  lane.configure({.enabled = true});
  require(f.owner().quiet_prefix(8) == 8);
  lane.receive_word(sport_data);
  require(f.owner().quiet_prefix(8) == 0);
  f.owner().deliver_event();
  const auto transfer = must(f.owner().snapshot().arbiter.transfer);
  require(transfer.candidate.group == Group::sport01 && transfer.candidate.channel == 1);
  require(f.owner().advance_idle(f.owner().quiet_prefix(8)));
  f.owner().deliver_event();
  require(f.memory.read({.address = sport_address}) == sport_data);
}

void select_local_idp_before_its_first_memory_grant() {
  using Phase = lead_a1::SharcPeripheralPhase;
  for (const auto phase : {Phase::gap, Phase::active}) {
    Fixture baseline;
    Fixture candidate;
    for (auto *test : {&baseline, &candidate}) {
      test->pdap_ready(1);
      test->dai_interrupt.write(dai_rising, idp0_event);
      lead_a1::SharcDmaFabricState initial;
      initial.arbiter.mode = test->control.dma_rotation();
      initial.memory_bus.next_phase = phase;
      test->bind(initial, true);
    }
    const auto before = candidate.owner().snapshot();
    const auto receiver = candidate.pdap.snapshot();
    require(candidate.owner().quiet_prefix(8) == 1 && !candidate.owner().advance_idle(2));
    require(candidate.owner().snapshot() == before && candidate.pdap.snapshot() == receiver);
    baseline.owner().deliver_event();
    require(candidate.owner().advance_idle(1));
    const auto selected = candidate.owner().snapshot();
    const auto transfer = must(selected.arbiter.transfer);
    const auto word = must(must(candidate.owner().local_grant()).word);
    require(word.kind == lead_a1::AccessKind::write && word.access.address == pdap_address &&
            word.value == pdap_data && candidate.owner().snapshot() == selected);
    require(selected == baseline.owner().snapshot() && transfer.candidate.group == Group::idp &&
            transfer.remaining_half_pclk == lead_a1::SharcDmaTransfer::launch_delay &&
            !transfer.submitted && candidate.pdap.snapshot() == receiver &&
            candidate.dai_interrupt.read(dai_shadow_low) == 0);
    constexpr unsigned replay_clocks = 4;
    for (unsigned clock = 0; clock < replay_clocks; ++clock) {
      baseline.owner().deliver_event();
      candidate.owner().deliver_event();
      require(candidate.owner().snapshot() == baseline.owner().snapshot() &&
              candidate.pdap.snapshot() == baseline.pdap.snapshot() &&
              candidate.dai_interrupt.read(dai_shadow_low) ==
                  baseline.dai_interrupt.read(dai_shadow_low));
    }
    require(candidate.memory.read({.address = pdap_address}) == pdap_data &&
            candidate.dai_interrupt.read(dai_shadow_low) == idp0_event);
  }
}

void idle_run_preserves_first_real_grant() {
  for (const unsigned clocks : {33U, 4096U}) {
    Fixture reference;
    Fixture batched;
    lead_a1::SharcDmaFabricState initial;
    initial.arbiter.mode = false;
    reference.bind(initial, true);
    batched.bind(initial, true);
    for (unsigned clock = 0; clock < clocks; ++clock) { reference.owner().deliver_event(); }
    require(batched.owner().advance_idle(clocks));
    const auto after = batched.owner().snapshot();
    require(after == reference.owner().snapshot());
    require(after.memory_bus.clocks == clocks);
    const auto phase = (clocks & 1U) != 0 ? lead_a1::SharcPeripheralPhase::gap
                                          : lead_a1::SharcPeripheralPhase::active;
    require(after.memory_bus.next_phase == phase);

    for (auto *next : {&reference, &batched}) {
      next->sport_ready();
      next->pdap_ready(1);
      next->spi_ready();
    }
    require(!batched.owner().advance_idle(8));
    require(batched.owner().snapshot() == after);
    for (unsigned clock = 0; clock < 8; ++clock) {
      reference.owner().deliver_event();
      batched.owner().deliver_event();
      require(batched.owner().snapshot() == reference.owner().snapshot());
      if (clock == 0) { require(selected(batched) == Group::sport01); }
    }
    require(batched.memory.read({.address = sport_address}) == sport_data);
    require(batched.memory.read({.address = pdap_address}) == pdap_data);
    require(batched.memory.read({.address = spi_address}) == spi_data);
  }
}

bool advance_idle_pair(Fixture &first, Fixture &peer, std::uint64_t clocks) {
  if (!first.owner().can_advance_idle(clocks) || !peer.owner().can_advance_idle(clocks)) {
    return false;
  }
  require(first.owner().advance_idle(clocks) && peer.owner().advance_idle(clocks));
  return true;
}

void pair_refuses_the_second_fabric_before_advancing_the_first() {
  Fixture first;
  Fixture peer;
  const lead_a1::SharcDmaFabricState first_start{
      .memory_bus = {}, .arbiter = {.mode = false}, .chain = {}};
  auto peer_start = first_start;
  peer_start.memory_bus.next_phase = lead_a1::SharcPeripheralPhase::gap;
  first.bind(first_start);
  peer.bind(peer_start);
  peer.sport_ready();
  constexpr std::uint64_t clocks = 33;
  require(first.owner().can_advance_idle(clocks) && !peer.owner().can_advance_idle(clocks));
  require(!advance_idle_pair(first, peer, clocks) && first.owner().snapshot() == first_start &&
          peer.owner().snapshot() == peer_start);
  peer.pair_ticks();
  peer.pair_ticks();
  require(peer.memory.read({.address = sport_address}) == sport_data);
  require(advance_idle_pair(first, peer, clocks));
  require(first.owner().snapshot().memory_bus.clocks == clocks &&
          first.owner().snapshot().memory_bus.next_phase == lead_a1::SharcPeripheralPhase::gap);
  require(peer.owner().snapshot().memory_bus.clocks == clocks + 4 &&
          peer.owner().snapshot().memory_bus.next_phase == lead_a1::SharcPeripheralPhase::active);
}

void idle_run_stops_at_pending_control_effect() {
  Fixture fixture;
  lead_a1::SharcDmaFabricState initial;
  initial.arbiter.mode = false;
  fixture.bind(initial);
  fixture.control.write(control_word, rotating_dma_control);
  fixture.control.advance_internal_clocks(1);
  const auto control = fixture.control.snapshot();
  require(!fixture.owner().advance_idle(16));
  require(fixture.owner().snapshot() == initial && fixture.control.snapshot() == control);
  for (unsigned clock = 0; clock < control.dma_commands.size(); ++clock) {
    fixture.owner().deliver_event();
  }
  require(fixture.owner().snapshot().arbiter.mode == true);
  require(fixture.owner().advance_idle(16));
}
}

int main() try {
  playback_priority_and_bus_phase();
  playback_chain();
  playback_failure_and_repair();
  playback_refuses_unsettled_bus();
  real_producers_and_mode_changes_order();
  failure_and_independent_owner_repair();
  dai_latch_requires_the_final_grant();
  dai_event_masks_and_latch_clear_order();
  tcb_owns_both_buses_until_publication();
  tcb_waits_for_an_already_launched_iod1_carry();
  local_descriptor_reads_in_order();
  dma_windows_end_at_launch_reads_and_publication();
  failed_tcb_word_restores_and_retries_without_time();
  malformed_bus_owner_pair();
  first_two_sport_pairs_can_own_the_fabric();
  sport_launch_on_active_phase();
  queued_word_waits_for_sram();
  second_lane_owns_the_only_request();
  select_local_idp_before_its_first_memory_grant();
  idle_run_preserves_first_real_grant();
  pair_refuses_the_second_fabric_before_advancing_the_first();
  idle_run_stops_at_pending_control_effect();
  std::cout << "Real SPI/PDAP/SPORT arbitration, RAM/IRQ/order/fault/restore expectations pass\n";
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
