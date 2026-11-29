// SPDX-License-Identifier: GPL-3.0-only
#include "arm/core/arm.hpp"
#include "arm/core/arm_mmu.hpp"
#include "arm/core/arm_system.hpp"
#include "arm/peripherals/aintc.hpp"
#include "arm/peripherals/gpio.hpp"
#include "arm/peripherals/pll_reset_status.hpp"
#include "arm/peripherals/pruss_intc.hpp"
#include "arm/peripherals/psc.hpp"
#include "arm/peripherals/spi.hpp"
#include "arm/peripherals/syscfg.hpp"
#include "arm/peripherals/timer64p.hpp"
#include "board/panel_scan_port.hpp"
#include "board/processor_links.hpp"
#include "board/scheduler.hpp"
#include "board/spi_nor_link.hpp"
#include "board/spi_sharc_bus.hpp"
#include "board/spi_sharc_link.hpp"
#include "common/memory.hpp"
#include "sharc/core/sharc.hpp"
#include "sharc/memory/sharc_iop_bridge.hpp"
#include "sharc/memory/sharc_memory.hpp"
#include "sharc/memory/sharc_memory_bus.hpp"
#include "sharc/memory/sharc_memory_view.hpp"
#include "sharc/peripherals/sharc_boot.hpp"
#include "sharc/peripherals/sharc_clock.hpp"
#include "sharc/peripherals/sharc_control.hpp"
#include "sharc/peripherals/sharc_spi.hpp"
#include "sharc/peripherals/sharc_spi_port.hpp"
#include "sharc/pipeline/sharc_fetch.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <optional>
#include <source_location>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace {

constexpr std::uint32_t code = 0xc0000000;
constexpr std::uint32_t spi0_base = 0x01c41000;
constexpr std::uint32_t spi1_base = 0x01e12000;
constexpr std::uint32_t psc0_base = 0x01c10000;
constexpr std::uint32_t psc1_base = 0x01e27000;
constexpr std::uint32_t gpio_base = 0x01e26000;
constexpr std::uint32_t syscfg_base = 0x01c14000;
constexpr std::uint32_t bootcfg_address = syscfg_base + 0x20;
constexpr std::uint32_t object = 0x6000;
constexpr std::uint32_t buffer = 0x6800;
constexpr std::uint32_t stack = 0x8000;
constexpr std::uint32_t sentinel = 0x1000;
constexpr std::uint32_t clock_input = 200000000;
constexpr std::uint32_t requested_frequency = 44444000;
constexpr std::uint32_t expected_format = 0x14120210;
constexpr std::uint32_t template1 = 0x01010000;
constexpr std::uint32_t enabled = 0x01000003;
constexpr std::uint32_t loopback = 0x01010003;
constexpr std::uint32_t data0 = 0x38;
constexpr std::uint32_t data1 = 0x3c;
constexpr std::uint32_t receive_data = 0x40;
constexpr std::uint32_t format1 = 0x54;
constexpr std::uint32_t gpio_mask = 0x7800;
constexpr std::uint32_t backend_member = 0x4c;
constexpr std::uint32_t endpoint_member = 0x7c;
constexpr unsigned int constructor_entry = 192;
constexpr unsigned int enable_entry = 292;
constexpr unsigned int configure_entry = 472;
constexpr unsigned int write_block_entry = 292;
constexpr unsigned int read_block_entry = 380;
constexpr unsigned int write_halfwords_entry = 468;
constexpr unsigned int gpio_pins = 144;
constexpr std::uint32_t serial_pins = 0xe01;
constexpr std::uint32_t delay_fields = 0x01010000;
constexpr std::uint32_t gpio_clear = 0x44;
constexpr std::uint32_t dsp_reset = 0x8c000;
constexpr std::uint32_t dsp_boot_idle = 0x8c004;
constexpr std::uint32_t dsp_boot_start = 0x8c005;
constexpr std::uint32_t dsp_ready_return = 0x8c008;
constexpr std::uint32_t uploader_status = 0xb80000df;
constexpr std::uint32_t uploader_clear = 0x46;
constexpr std::uint32_t dsp_sysctl = 0x30024;
constexpr std::uint16_t uploader_unconnected = 0xfff3;
constexpr std::uint16_t all_gpio_bits = 0xffff;

struct Placement {
  std::uint32_t controller;
  std::uint32_t factory;
  std::uint32_t endpoint;
  std::uint32_t clock;
  std::uint32_t bins;
  std::uint32_t bss;
  std::uint32_t heap;
  std::uint32_t globals;
  std::uint32_t scratch;
};

constexpr std::array<Placement, 2> placements{{{.controller = 0xc018c998,
                                                .factory = 0xc0173494,
                                                .endpoint = 0xc01758a4,
                                                .clock = 0xc02f7e38,
                                                .bins = 0xc030012c,
                                                .bss = 0xc0300550,
                                                .heap = 0xc0774ac8,
                                                .globals = 0xc0767fdc,
                                                .scratch = 0xc076807c},
                                               {.controller = 0xc0042aec,
                                                .factory = 0xc002ef88,
                                                .endpoint = 0xc0031398,
                                                .clock = 0xc0087948,
                                                .bins = 0xc008a014,
                                                .bss = 0xc008a438,
                                                .heap = 0xc00a9690,
                                                .globals = 0xc00a8174,
                                                .scratch = 0xc00a8214}}};

struct Event {
  std::uint32_t offset;
  unsigned int width;
  std::uint64_t value;
  bool write{};
  std::uint64_t instruction{};
};

template <typename Device> class Recorded final : public lead_a1::MemoryDevice {
public:
  explicit Recorded(const std::uint64_t &clock) : clock_(clock) {}

  template <typename Initial, typename... Extra>
  Recorded(const Initial &initial, const std::uint64_t &clock, const Extra &...extra)
      : device(initial, extra...), clock_(clock) {}

  std::uint64_t read(lead_a1::MemoryAccess access) override {
    const auto value = device.read(access);
    events.push_back({.offset = access.address,
                      .width = access.size,
                      .value = value,
                      .write = false,
                      .instruction = clock_});
    return value;
  }

  void write(lead_a1::MemoryAccess access, std::uint64_t value) override {
    device.write(access, value);
    events.push_back({.offset = access.address,
                      .width = access.size,
                      .value = value,
                      .write = true,
                      .instruction = clock_});
  }

  void begin_instruction() override {
    checkpoint = events.size();
    device.begin_instruction();
  }

  void commit_instruction() noexcept override { device.commit_instruction(); }

  void abort_instruction() noexcept override {
    events.resize(checkpoint);
    device.abort_instruction();
  }

  Device device;
  std::vector<Event> events;
  std::size_t checkpoint{};

  const std::uint64_t &clock_;
};

struct ClockedPsc {
  Recorded<lead_a1::Psc> registers;
  std::optional<std::uint64_t> due;

  ClockedPsc(lead_a1::PscInstance instance,
             const std::uint64_t &ticks,
             std::optional<std::uint32_t> idle_ptcmd_sample,
             lead_a1::PscModuleStates initial = {})
      : registers(instance, ticks, idle_ptcmd_sample, initial) {}

  void clock(std::uint64_t tick, lead_a1::Spi &spi) {
    auto &psc = registers.device;
    // Explicit board cadence for the reset fixture. No hardware speed claim.
    constexpr unsigned int transition_ticks = 3;
    if (psc.transitioning() && !due) { due = tick + transition_ticks; }
    if (due && *due <= tick) {
      psc.complete_transition();
      due.reset();
    }
    const auto state = psc.spi_state();
    using State = lead_a1::ModuleState;
    spi.set_module_power(
        {.clock_enabled = state == State::enabled || state == State::sync_reset,
         .reset_asserted = state == State::sync_reset || state == State::reset_disabled});
  }
};

struct TimerClock {
  std::uint64_t period;
  std::uint64_t first_edge;
};

struct PanelInputs {
  std::optional<std::uint8_t> select_one;
  std::optional<std::uint16_t> gpio_bank4;
};

constexpr std::array timer_bases{0x01c20000U, 0x01c21000U};
constexpr std::array timer_irqs{std::array{21U, 22U}, std::array{23U, 24U}};

struct ClockedTimers {
  TimerClock auxclk;
  std::array<Recorded<lead_a1::Timer64p>, 2> registers;

  ClockedTimers(TimerClock clock, const std::uint64_t &ticks)
      : auxclk(clock),
        registers{Recorded<lead_a1::Timer64p>(ticks), Recorded<lead_a1::Timer64p>(ticks)} {}

  void clock(std::uint64_t tick, lead_a1::Aintc &aintc) {
    if (tick < auxclk.first_edge || (tick - auxclk.first_edge) % auxclk.period != 0) { return; }
    for (std::size_t i = 0; i < registers.size(); ++i) {
      const auto matches = registers[i].device.clock();
      if (matches.timer12) { aintc.pulse(timer_irqs[i][0]); }
      if (matches.timer34) { aintc.pulse(timer_irqs[i][1]); }
    }
  }
};

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("Original SPI expectation at line " + std::to_string(where.line()));
  }
}

std::vector<std::byte> read_image(const std::filesystem::path &path) {
  std::ifstream input(path, std::ios::binary);
  const std::vector<char> bytes{std::istreambuf_iterator<char>(input),
                                std::istreambuf_iterator<char>()};
  if (!input || bytes.empty()) { throw std::runtime_error("Missing original SPI image"); }
  const auto view = std::as_bytes(std::span(bytes));
  return {view.begin(), view.end()};
}

struct Fixture {
  std::span<const std::byte> reference_image;
  std::uint64_t ticks{};
  Recorded<lead_a1::Spi> spi0{lead_a1::SpiResetReference{.chip_selects = 3, .previous_hold = {}},
                              ticks};
  Recorded<lead_a1::Spi> spi1{lead_a1::SpiResetReference{.chip_selects = 3, .previous_hold = {}},
                              ticks};
  Recorded<lead_a1::Gpio> gpio{lead_a1::Gpio::reset_reference(gpio_pins), ticks};
  lead_a1::Memory memory;
  lead_a1::PllResetStatus pll_reset;
  std::optional<Recorded<lead_a1::Syscfg>> syscfg;
  std::optional<ClockedPsc> psc0;
  std::optional<ClockedPsc> psc1;
  std::optional<Recorded<lead_a1::PrussIntc>> pruss_intc;
  std::optional<lead_a1::Aintc> aintc;
  std::optional<ClockedTimers> timers;
  std::optional<Recorded<lead_a1::PanelScanPort>> panel;
  std::optional<std::uint64_t> due;
  std::optional<std::uint64_t> spi1_due;
  std::vector<std::uint16_t> transmitted;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> flash_transfers;
  std::optional<lead_a1::SharcSpiBoot> dsp;
  std::uint64_t dsp_steps{};
  Recorded<lead_a1::SharcClock> clock{
      lead_a1::SharcClockReference{.configuration = 0, .input_stable = true, .reset_settled = true},
      dsp_steps};
  Recorded<lead_a1::SharcControl> control{std::optional<bool>{true}, dsp_steps};
  std::optional<Recorded<lead_a1::SharcSpi>> runtime;
  std::optional<lead_a1::SharcSpiPort> complete_spi_port;
  std::vector<unsigned int> dma_grants;
  lead_a1::SharcMemory dsp_memory;
  std::optional<lead_a1::SharcMemoryBus> boot_memory_bus;
  unsigned int dsp_channel{};
  lead_a1::Sharc *cooperative_dsp{};
  std::optional<lead_a1::SpiSharcLink> serial_link;
  lead_a1::SharcMemory other_memory;
  std::optional<lead_a1::SharcSpi> other_receiver;
  std::optional<lead_a1::SpiNorLink> flash;
  std::optional<lead_a1::SpiSharcBus> shared_bus;
  std::optional<lead_a1::SpiSharcBus> spi1_bus;
  bool external_serial_dma{};

  explicit Fixture(std::span<const std::byte> image) : reference_image(image) {
    memory.map_device({.address = spi0_base, .size = 0x1000, .name = "SPI0", .executable = false},
                      spi0);
    memory.map_device({.address = spi1_base, .size = 0x1000, .name = "SPI1", .executable = false},
                      spi1);
    memory.map_device({.address = gpio_base, .size = 0x1000, .name = "GPIO", .executable = false},
                      gpio);
  }

  Fixture(std::span<const std::byte> image, Placement placement) : Fixture(image) {
    map_uploader_memory(placement);
  }

  void map_uploader_memory(Placement placement) {
    const auto image = reference_image;
    constexpr std::uint32_t bin_bytes = 1040;
    const std::array<lead_a1::MemoryAccess, 2> data{
        {{.address = placement.clock, .size = 4}, {.address = placement.bins, .size = bin_bytes}}};
    std::uint32_t cursor = code;
    for (const auto &region : data) {
      const auto prefix = image.subspan(cursor - code, region.address - cursor);
      memory.map({.address = cursor,
                  .size = prefix.size(),
                  .name = "original executable CODE",
                  .writable = false},
                 prefix);
      memory.map({.address = region.address,
                  .size = region.size,
                  .name = "original mutable data",
                  .executable = false},
                 image.subspan(region.address - code, region.size));
      cursor = region.address + region.size;
    }
    const auto suffix = image.subspan(cursor - code);
    memory.map({.address = cursor,
                .size = suffix.size(),
                .name = "original CODE suffix",
                .writable = false},
               suffix);
    constexpr unsigned int heap_bytes = 0x8000;
    const std::vector<std::byte> zeros(placement.heap - placement.bss + heap_bytes);
    memory.map({.address = placement.bss,
                .size = zeros.size(),
                .name = "owned zero BSS/heap",
                .executable = false},
               zeros);
    constexpr std::uint32_t caller = 0x4000;
    constexpr std::size_t caller_bytes = 0x5000;
    const std::vector<std::byte> pattern(caller_bytes, std::byte{0xa5});
    memory.map({.address = caller, .size = pattern.size(), .name = "owned caller RAM"}, pattern);
    memory.write({.address = placement.clock, .size = 4}, clock_input);
  }

  lead_a1::SpiSharcLink &connection() {
    if (!serial_link) { throw std::logic_error("Missing original SPI/SHARC connection"); }
    return *serial_link;
  }

  void connect_peer(bool held_in_reset = false) {
    if (!runtime || shared_bus || other_receiver || dsp_channel > 1) {
      throw std::logic_error("Invalid shared original SPI receiver setup");
    }
    other_receiver.emplace(lead_a1::SharcSpiSlaveBootReference{});
    const auto primary = connection().wiring();
    auto secondary = primary;
    secondary.select_pin = 11 + (1 - dsp_channel);
    const std::array endpoints{lead_a1::SpiSharcEndpoint{.receiver = &runtime->device,
                                                         .memory = &dsp_memory,
                                                         .wiring = primary,
                                                         .held_in_reset = held_in_reset},
                               lead_a1::SpiSharcEndpoint{.receiver = &*other_receiver,
                                                         .memory = &other_memory,
                                                         .wiring = secondary,
                                                         .held_in_reset = held_in_reset}};
    auto *primary_flash = flash && flash->uses(spi0.device) ? &*flash : nullptr;
    shared_bus.emplace(spi0.device, gpio.device, endpoints, primary_flash);
  }

  void connect_flash(std::span<const std::byte> image, unsigned int controller) {
    auto &master = controller == 0 ? spi0.device : spi1.device;
    flash.emplace(master, image, true);
    if (controller == 1) {
      spi1_bus.emplace(master, gpio.device, std::span<const lead_a1::SpiSharcEndpoint>{}, &*flash);
    }
  }

  void service_serial_dma() {
    if (!runtime) { throw std::logic_error("Missing SPI DMA owner"); }
    auto &engine = runtime->device;
    if (boot_memory_bus) {
      constexpr auto master = lead_a1::SharcMemoryMaster::io0;
      const auto request = engine.dma_word_request();
      if (!request) { return; }
      boot_memory_bus->request(master, *request);
      boot_memory_bus->advance();
      if (!boot_memory_bus->grant(master)) { boot_memory_bus->advance(); }
      engine.service_dma_word(*boot_memory_bus);
      dma_grants.push_back(1);
      return;
    }
    const auto count = engine.service_dma(dsp_memory);
    if (count != 0) { dma_grants.push_back(count); }
  }

  lead_a1::SpiInput serial_input() {
    if (shared_bus) { return shared_bus->input(true); }
    auto &wires = connection();
    if (runtime) { return wires.input(runtime->device, true); }
    if (dsp) { return wires.input(*dsp, true); }
    throw std::logic_error("Missing SPI input owner");
  }

  void observe_dsp() {
    if (!dsp && !runtime) { return; }
    auto &wires = connection();
    const auto serial = spi0.device.pins();
    constexpr std::uint16_t clock_pin = 0x200;
    constexpr std::uint16_t data_pin = 0x400;
    if (!shared_bus) {
      require((serial.enabled & (clock_pin | data_pin)) == (clock_pin | data_pin));
    }
    if (runtime) {
      if (shared_bus) {
        shared_bus->observe();
      } else {
        wires.observe(runtime->device);
      }
      // Explicit functional owner grant between ARM instructions/serial edges.
      // Cooperative stepping below is an explicit functional reference,
      // not physical IOP bus timing or a measured processor-clock ratio.
      if (!external_serial_dma) { service_serial_dma(); }
      if (cooperative_dsp != nullptr && runtime->device.state().interrupt_pending) {
        constexpr std::uint32_t primary_spi = 0x1000;
        cooperative_dsp->latch_interrupt(primary_spi);
        runtime->device.acknowledge_interrupt();
      }
    } else if (dsp) {
      wires.observe(*dsp);
    }
  }

  void record_spi_word(const lead_a1::SpiTransfer &before,
                       const lead_a1::SpiTransfer &after,
                       bool flash_selected,
                       std::uint32_t controller) {
    if (flash_selected) {
      constexpr unsigned int received_bits = 16;
      const auto data = (std::uint32_t{before.word.data} << received_bits) | after.received;
      flash_transfers.emplace_back(controller, data);
    } else if (controller == spi0_base) {
      transmitted.push_back(before.word.data);
    }
  }

  static void stop_or_hold_spi_clock(const lead_a1::Spi &master,
                                     std::optional<std::uint64_t> &deadline) {
    if (!master.state().active) {
      deadline.reset();
    } else if (deadline) {
      ++*deadline;
    }
  }

  void clock_spi(lead_a1::Spi &master,
                 std::optional<std::uint64_t> &deadline,
                 const lead_a1::SpiSharcBus *spi1_connection) {
    const auto observe = [&] {
      if (spi1_connection != nullptr) {
        spi1_connection->observe();
      } else {
        observe_dsp();
      }
    };
    observe();
    const auto interval = master.next_event();
    if (!interval) {
      stop_or_hold_spi_clock(master, deadline);
      return;
    }
    if (!deadline) { deadline = ticks + *interval; }
    while (deadline && *deadline <= ticks) {
      const auto before = master.state().active;
      const bool flash_selected = flash && flash->uses(master) && flash->selected();
      if (spi1_connection != nullptr) {
        master.advance(spi1_connection->input(true));
        observe();
      } else if (dsp || runtime) {
        // An explicit weak pull-up applies only when the slave output is undriven.
        master.advance(serial_input());
        observe();
      } else {
        master.advance();
      }
      const auto after = master.state().active;
      if (before && after && !before->receive_committed && after->receive_committed) {
        record_spi_word(
            *before, *after, flash_selected, spi1_connection == nullptr ? spi0_base : spi1_base);
      }
      const auto next = master.next_event();
      if (next) {
        *deadline += *next;
      } else {
        deadline.reset();
      }
    }
  }

  void clock_psc0() {
    if (!psc0) { return; }
    psc0->clock(ticks, spi0.device);
    if (pruss_intc) {
      const auto state = psc0->registers.device.pru_state();
      if (!state) { throw std::logic_error("Missing PSC0 PRU module state"); }
      pruss_intc->device.set_module_state(*state);
    }
  }

  void progress() {
    ++ticks;
    clock_psc0();
    if (psc1) { psc1->clock(ticks, spi1.device); }
    if (timers) {
      if (!aintc) { throw std::logic_error("Missing AINTC for Timer64P clocks"); }
      timers->clock(ticks, *aintc);
    }
    if (syscfg) {
      spi0.device.set_output_pad_mask(syscfg->device.spi_output_mask(0));
      spi1.device.set_output_pad_mask(syscfg->device.spi_output_mask(1));
    }
    clock_spi(spi0.device, due, nullptr);
    if (spi1_bus) { clock_spi(spi1.device, spi1_due, &*spi1_bus); }
  }
};

constexpr std::uint32_t base_control = 0x50078;

lead_a1::ArmSystemInitial profile() {
  return {.control = base_control,
          .instruction_cache_bytes = {},
          .data_cache_bytes = {},
          .instruction_cache_invalid = true,
          .data_cache_invalid = true,
          .instruction_lockdown = {},
          .data_lockdown = {},
          .write_buffer = std::vector<lead_a1::ArmBufferedWrite>{},
          .writeback_buffer_empty = true,
          .mmu = {}};
}

lead_a1::ArmState call(Fixture &fixture,
                       const std::filesystem::path &spec,
                       std::uint32_t entry,
                       std::array<std::uint32_t, 4> args,
                       unsigned int limit = 20000) {
  lead_a1::ArmState initial;
  constexpr std::uint32_t status = 0xb80000df;
  constexpr std::uint32_t marker = 0x11223300;
  initial.cpsr = status;
  for (unsigned int reg = 0; reg < 13; ++reg) { initial.registers[reg] = marker + reg; }
  for (unsigned int reg = 0; reg < args.size(); ++reg) { initial.registers[reg] = args[reg]; }
  initial.registers[13] = stack;
  initial.registers[14] = sentinel;
  initial.registers[15] = entry;
  lead_a1::Arm cpu(fixture.memory, spec, initial, profile());
  unsigned int count{};
  auto pc = entry;
  while (pc != sentinel && count < limit) {
    const auto step = cpu.step();
    require(!step.exception);
    pc = step.after;
    fixture.progress();
    if (fixture.cooperative_dsp != nullptr) {
      static_cast<void>(fixture.cooperative_dsp->step());
      ++fixture.dsp_steps;
    }
    ++count;
  }
  const auto result = cpu.state();
  require(result.registers[15] == sentinel && count < limit && result.registers[13] == stack);
  for (unsigned int reg = 4; reg < 12; ++reg) { require(result.registers[reg] == marker + reg); }
  return result;
}

void controllers(Fixture &fixture, const std::filesystem::path &spec, Placement placement) {
  for (const unsigned int index : {0U, 1U}) {
    static_cast<void>(
        call(fixture, spec, placement.controller + constructor_entry, {object, index, 0, 0}));
    require(fixture.memory.read({.address = object, .size = 4}) ==
            (index == 0 ? spi0_base : spi1_base));
    const auto state = index == 0 ? fixture.spi0.device.state() : fixture.spi1.device.state();
    require(state.control == enabled && state.pin_function == serial_pins &&
            state.delay == delay_fields);
    require(state.defaults == 3 && !state.previous_hold && !state.active);
    static_cast<void>(call(fixture, spec, placement.controller + enable_entry, {object, 2, 0, 0}));
    const auto disabled = index == 0 ? fixture.spi0.device.state() : fixture.spi1.device.state();
    require(disabled.control == 3);
    fixture.memory.write({.address = stack, .size = 4}, 1);
    fixture.memory.write({.address = stack + 4, .size = 4}, 0);
    fixture.memory.write({.address = stack + 8, .size = 4}, 16);
    const auto &events = index == 0 ? fixture.spi0.events : fixture.spi1.events;
    const auto checkpoint = events.size();
    const auto result = call(
        fixture, spec, placement.controller + configure_entry, {object, 1, requested_frequency, 1});
    constexpr std::uint32_t frequency = 33333333;
    require(result.registers[0] == frequency);
    const auto formatted = index == 0 ? fixture.spi0.device.state() : fixture.spi1.device.state();
    require(formatted.formats[1] == expected_format);
    require(fixture.memory.read({.address = object + 8, .size = 4}) == template1);
    constexpr std::array<std::uint32_t, 10> expected{0x14000000,
                                                     0x14000000,
                                                     0x14000000,
                                                     0x14000000,
                                                     0x14100000,
                                                     0x14100000,
                                                     0x14120000,
                                                     0x14120000,
                                                     0x14120200,
                                                     0x14120210};
    require(events.size() == checkpoint + (expected.size() * 2));
    for (std::size_t step = 0; step < expected.size(); ++step) {
      const auto &load = events[checkpoint + (step * 2)];
      const auto &store = events[checkpoint + (step * 2) + 1];
      require(!load.write && load.offset == format1 && load.width == 4);
      require(load.value == (step == 0 ? 0 : expected[step - 1]));
      require(store.write && store.offset == format1 && store.width == 4 &&
              store.value == expected[step]);
    }
  }
}

std::uint32_t
factory(Fixture &fixture, const std::filesystem::path &spec, Placement placement, bool reused) {
  const auto result = call(fixture, spec, placement.factory, {0, 0, 0, 0});
  const auto pointer = result.registers[0];
  if (!pointer) { throw std::logic_error("Unknown original endpoint pointer"); }
  const auto endpoint = *pointer;
  const auto expected = placement.heap + (reused ? 80 : 32);
  require(endpoint == expected);
  require(fixture.memory.read({.address = placement.globals + endpoint_member, .size = 4}) ==
          endpoint);
  const auto backend =
      fixture.memory.read({.address = placement.globals + backend_member, .size = 4});
  require(backend == placement.heap + 8);
  require(fixture.memory.read({.address = endpoint + 4, .size = 4}) == backend);
  require(fixture.memory.read({.address = endpoint + 8, .size = 1}) == 1);
  const auto state = fixture.spi0.device.state();
  require(state.formats[1] == expected_format && state.control == enabled && !state.previous_hold);
  require(fixture.gpio.device.state().banks[2].output == gpio_mask);
  require(fixture.gpio.device.drives()[2].high == gpio_mask);
  return endpoint;
}

void check_transfers(Fixture &fixture, unsigned int count, bool zeros) {
  require(fixture.transmitted.size() == count);
  if (!zeros) {
    for (unsigned int index = 0; index < count; ++index) {
      require(fixture.transmitted[index] == 0x100 + index);
    }
  } else {
    for (const auto word : fixture.transmitted) { require(word == 0); }
  }
  unsigned int writes{};
  unsigned int reads{};
  for (const auto &event : fixture.spi0.events) {
    if (event.write && (event.offset == data0 || event.offset == data1)) {
      require(event.width == 4);
      ++writes;
    }
    if (!event.write && event.offset == receive_data && event.width == 4) { ++reads; }
  }
  require(writes == count && reads == count + (zeros ? 0 : 1));
}

void transport(Fixture &fixture,
               const std::filesystem::path &spec,
               Placement placement,
               std::uint32_t endpoint) {
  fixture.spi0.device.write({.address = 4, .size = 4}, loopback);
  for (unsigned int index = 0; index < 8; ++index) {
    fixture.memory.write({.address = buffer + (index * 2), .size = 2}, 0x100 + index);
  }
  for (const unsigned int words : {1U, 3U}) {
    fixture.spi0.events.clear();
    fixture.gpio.events.clear();
    fixture.transmitted.clear();
    static_cast<void>(
        call(fixture, spec, placement.endpoint + write_block_entry, {endpoint, 1, buffer, words}));
    check_transfers(fixture, words * 2, false);
    require(fixture.gpio.events.size() == 2 && fixture.gpio.events[0].width == 2);
    require(fixture.gpio.events[0].offset == gpio_clear && fixture.gpio.events[0].value == 0x1000);
    require(fixture.gpio.events[1].offset == 0x40 && fixture.gpio.events[1].value == 0x1000);
    require(fixture.spi0.events.front().offset == data1 + 3 &&
            fixture.spi0.events.front().width == 1);
    require(fixture.spi0.events.front().instruction < fixture.gpio.events[0].instruction);
    require(fixture.gpio.events[1].instruction > fixture.spi0.events.back().instruction);
    require(fixture.memory.read({.address = placement.scratch, .size = 2}) ==
            0x100 + (words * 2) - 1);
  }
  for (const unsigned int count : {0U, 1U}) {
    fixture.spi0.events.clear();
    fixture.transmitted.clear();
    static_cast<void>(call(
        fixture, spec, placement.endpoint + write_halfwords_entry, {endpoint, buffer, count, 0}));
    check_transfers(fixture, 2, false);
  }
  fixture.spi0.events.clear();
  fixture.gpio.events.clear();
  fixture.transmitted.clear();
  constexpr std::uint32_t guard = 0xa5a5;
  fixture.memory.write({.address = buffer + 8, .size = 2}, guard);
  static_cast<void>(
      call(fixture, spec, placement.endpoint + read_block_entry, {endpoint, 0, buffer, 2}));
  check_transfers(fixture, 4, true);
  for (unsigned int offset = 0; offset < 8; offset += 2) {
    require(fixture.memory.read({.address = buffer + offset, .size = 2}) == 0);
  }
  require(fixture.memory.read({.address = buffer + 8, .size = 2}) == guard);
  require(fixture.gpio.events[0].value == 0x800 && fixture.gpio.events[1].value == 0x800);
  require(!fixture.spi0.device.state().visible_full && !fixture.spi0.device.state().receive);
}

void kernel_prefix(lead_a1::SharcMemory &memory, std::uint32_t entry) {
  lead_a1::Sharc cpu(memory, lead_a1::Sharc::reset_reference_214xx(entry));
  constexpr unsigned int prefix_instructions = 8;
  for (unsigned int step = 0; step < prefix_instructions; ++step) {
    require(cpu.state().pc == entry + step);
    static_cast<void>(cpu.step());
  }
  constexpr std::uint32_t clock_setup = 0x8c091;
  constexpr std::uint32_t return_frame = 0x108c008;
  constexpr unsigned int imask = 11;
  constexpr unsigned int irptl = 10;
  require(cpu.state().pc == clock_setup && cpu.state().depth == 1);
  require(cpu.state().pc_stack[0] == return_frame && !cpu.state().branch);
  // EMUI/RSTI remain unmaskable (RO bits0/1) despite the original IMASK=0.
  require(cpu.state().system[imask].value == 3 && cpu.state().system[irptl].value == 0);
  const auto before = cpu.state();
  bool stopped{};
  try {
    static_cast<void>(cpu.step());
  } catch (const std::exception &error) {
    const std::string message(error.what());
    require(message.find("native48 pc=0x8c091") != std::string::npos);
    require(message.find("read pc=0x8c091 word-address=0x2000 bits=32") != std::string::npos);
    require(message.find("Unmapped SHARC IOP register") != std::string::npos);
    stopped = true;
  }
  require(stopped && cpu.state() == before && !memory.active());
}

void check_clock_transactions(const Fixture &fixture) {
  constexpr std::array<std::uint32_t, 6> writes{0x248, 0x8148, 0x148, 0x8052, 0x52, 0x40212};
  constexpr std::array<std::uint32_t, 5> reads{8, 0x8148, 0x148, 0x8052, 0x52};
  unsigned int written{};
  unsigned int read{};
  for (const auto &event : fixture.clock.events) {
    require(event.width == 4 && event.offset == 0);
    if (event.write) {
      require(written < writes.size() && event.value == writes[written]);
      ++written;
    } else {
      require(read < reads.size() && event.value == reads[read]);
      ++read;
    }
  }
  require(written == writes.size() && read == reads.size());
}

enum class KernelEntry : std::uint8_t { software, spi_boot };

unsigned int kernel_entry_offset(KernelEntry entry) {
  // A real initial RTI replaces five software-entry NOPs. No instruction is
  // skipped: this changes only the independently expected retirement counts.
  switch (entry) {
    case KernelEntry::software: return 0;
    case KernelEntry::spi_boot: return 4;
    default: throw std::logic_error("Invalid original kernel entry reference");
  }
}

lead_a1::SharcStep kernel_instruction(lead_a1::Sharc &cpu, lead_a1::SharcFetch *fetch) {
  if (fetch == nullptr) { return cpu.step(); }
  constexpr unsigned int clock_limit = 256;
  for (unsigned int clock = 0; clock < clock_limit; ++clock) {
    const auto bus = fetch->address_pm_request(cpu) ? lead_a1::SharcFetchBus::pm_data
                                                    : lead_a1::SharcFetchBus::available;
    static_cast<void>(fetch->advance_sequenced(cpu, bus));
    if (fetch->state().execute) { return cpu.step(*fetch); }
  }
  throw std::runtime_error("Original kernel instruction did not reach fetched Execute");
}

void flag_setup(Fixture &fixture,
                lead_a1::Sharc &cpu,
                KernelEntry entry = KernelEntry::software,
                lead_a1::SharcFetch *fetch = nullptr) {
  constexpr std::uint32_t dag_entry = 0x8c0b4;
  constexpr unsigned int instruction_count = 8293;
  constexpr std::uint32_t flag1_output_select = 8;
  constexpr std::uint32_t core_directions = 0xaa;
  constexpr unsigned int flags = 5;
  for (unsigned int index = 0; index < 2; ++index) {
    static_cast<void>(kernel_instruction(cpu, fetch));
    ++fixture.dsp_steps;
  }
  require(cpu.state().pc == dag_entry &&
          fixture.dsp_steps == instruction_count - kernel_entry_offset(entry));
  require(cpu.state().system[flags].known == core_directions &&
          cpu.state().system[flags].value == flag1_output_select);
  require(cpu.state().pending[flags] == cpu.state().system[flags]);
  require(cpu.state().effective[flags].known == core_directions &&
          cpu.state().effective[flags].value == 0);
  constexpr std::uint16_t other_flags = 0xfff0;
  require((cpu.flag_drives() ==
           lead_a1::SharcFlagDrive{.high_impedance = 15, .unresolved = other_flags}));
  require(cpu.state().flag_inputs.known == 0); // No ARM connection/pull-up invented.
}

struct KernelClearReference {
  struct ClearSpan {
    std::uint32_t address;
    unsigned int words;
  };

  static constexpr std::uint32_t kernel = 0x92000;
  static constexpr unsigned int kernel_words = 384;
  static constexpr std::array<ClearSpan, 4> spans{{{.address = 0x92180, .words = 0xbe80},
                                                   {.address = 0xb2000, .words = 0xbfff},
                                                   {.address = 0xc0000, .words = 0x7fff},
                                                   {.address = 0xe0000, .words = 0x7fff}}};
  static constexpr std::uint32_t tail_marker = 0x6e5d4c3b;
  std::array<std::uint32_t, kernel_words> preserved{};

  explicit KernelClearReference(Fixture &fixture) {
    for (unsigned int index = 0; index < preserved.size(); ++index) {
      preserved[index] =
          static_cast<std::uint32_t>(fixture.dsp_memory.read({.address = kernel + index}));
    }
    for (unsigned int index = 1; index < spans.size(); ++index) {
      fixture.dsp_memory.write({.address = spans[index].address + spans[index].words}, tail_marker);
    }
  }

  void check(const Fixture &fixture) const {
    for (const auto span : spans) {
      for (unsigned int index = 0; index < span.words; ++index) {
        require(fixture.dsp_memory.read({.address = span.address + index}) == 0);
      }
    }
    check_preserved(fixture);
  }

  void check_preserved(const Fixture &fixture) const {
    for (unsigned int index = 1; index < spans.size(); ++index) {
      require(fixture.dsp_memory.read({.address = spans[index].address + spans[index].words}) ==
              tail_marker);
    }
    for (unsigned int index = 0; index < preserved.size(); ++index) {
      require(fixture.dsp_memory.read({.address = kernel + index}) == preserved[index]);
    }
  }
};

void clear_ram(Fixture &fixture,
               lead_a1::Sharc &cpu,
               KernelEntry entry = KernelEntry::software,
               lead_a1::SharcFetch *fetch = nullptr) {
  const KernelClearReference reference(fixture);
  constexpr std::uint32_t caller = 0x8c008;
  constexpr unsigned int limit = 200000;
  while (cpu.state().pc != caller && fixture.dsp_steps < limit) {
    static_cast<void>(kernel_instruction(cpu, fetch));
    ++fixture.dsp_steps;
  }
  constexpr unsigned int expected_instructions = 171758;
  require(cpu.state().pc == caller &&
          fixture.dsp_steps == expected_instructions - kernel_entry_offset(entry));
  require(cpu.state().depth == 0 && cpu.state().loops_empty == true && !cpu.state().count_loop);
  constexpr std::uint32_t parent = 0x108c008;
  require(cpu.state().pc_stack[0] == parent); // Physical popped frame retained.
  reference.check(fixture);
  constexpr std::uint32_t final_index = 0xe7fff;
  constexpr std::uint64_t all_data_bits = 0xffffffffff;
  require(cpu.state().dag[0][0][0].value == final_index);
  require(cpu.state().data[0][0].value == 0 && cpu.state().data[0][0].known == all_data_bits);
  constexpr std::uint16_t remaining = 0xfff0;
  require((cpu.flag_drives() ==
           lead_a1::SharcFlagDrive{.high = 2, .high_impedance = 13, .unresolved = remaining}));
  require(cpu.state().flag_inputs.known == 0 && !cpu.state().pending[5]);
  require(fixture.control.events.empty() && fixture.control.device.state().effective == 4);
}

void loader_frontier(Fixture &fixture, lead_a1::Sharc &cpu) {
  constexpr unsigned int register_instructions = 11;
  for (unsigned int index = 0; index < register_instructions; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
  constexpr std::uint32_t compute_pc = 0x8c013;
  constexpr unsigned int instructions = 171769;
  require(cpu.state().pc == compute_pc && fixture.dsp_steps == instructions);
  constexpr std::uint32_t interrupt_enable = 0x1000;
  require(cpu.state().effective[2].value == interrupt_enable);
  for (const unsigned int reg : {0U, 4U, 8U, 12U, 15U}) {
    require(cpu.state().dag[0][2][reg].value == 0);
  }
  require(cpu.state().dag[0][1][5].value == 0 && cpu.state().dag[0][1][13].value == 0);
  require(cpu.state().dag[0][1][6].value == 1 && cpu.state().dag[0][1][14].value == 1);
  constexpr std::uint64_t sysctl_left_justified = 0x400;
  require(cpu.state().data[0][11].value == sysctl_left_justified);
  require(fixture.control.events.size() == 1);
  const auto &read = fixture.control.events.front();
  require(!read.write && read.offset == 0 && read.width == 4 && read.value == 4 &&
          read.instruction == instructions - 1);
  constexpr unsigned int setup_instructions = 5;
  for (unsigned int index = 0; index < setup_instructions; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
  constexpr std::uint32_t spi_pc = 0x8c034;
  constexpr unsigned int spi_instructions = 171774;
  require(cpu.state().pc == spi_pc && fixture.dsp_steps == spi_instructions);
  constexpr std::uint32_t saved_caller = 0x108c016;
  require(cpu.state().depth == 1 && cpu.state().pc_stack[0] == saved_caller);
  require(cpu.state().data[0][12] == cpu.state().data[0][11]);
  constexpr std::uint32_t alu_status_mask = 0x43f;
  require((cpu.state().system[6].value & alu_status_mask) == 0);
  constexpr std::uint32_t sysctl_word = 0x30024;
  require(cpu.state().dag[0][0][4].value == sysctl_word && cpu.state().system[15].value == 3);
  const auto before = cpu.state();
  const auto control = fixture.control.device.state();
  bool stopped{};
  try {
    static_cast<void>(cpu.step());
  } catch (const std::exception &error) {
    const std::string message(error.what());
    require(message.find("native48 pc=0x8c034") != std::string::npos);
    require(message.find("write pc=0x8c034 word-address=0x1081 bits=32") != std::string::npos);
    stopped = true;
  }
  require(stopped && cpu.state() == before && fixture.control.device.state() == control &&
          !fixture.dsp_memory.active());
}

struct HeaderInput {
  std::uint32_t routine;
  std::uint32_t endpoint;
  std::uint32_t source;
  std::uint32_t end;
  unsigned int records;
};

void integer_dispatch(Fixture &fixture, lead_a1::Sharc &cpu) {
  constexpr unsigned int dispatch_steps = 10;
  for (unsigned int index = 0; index < dispatch_steps; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
  constexpr std::uint32_t shift_pc = 0x8c04c;
  constexpr unsigned int total = 171801;
  require(cpu.state().pc == shift_pc && fixture.dsp_steps == total);
  require(cpu.state().data[0][0].value == 0 && cpu.state().depth == 0);
  const auto count = static_cast<std::uint32_t>(cpu.state().data[0][2].value >> 8);
  require(count > 1 && cpu.state().system[1].value == count);
  require(cpu.state().data[0][6].value == (std::uint64_t{count - 1} << 8));
  require(cpu.state().dag[0][0][0].value == (cpu.state().data[0][3].value >> 8));
  constexpr std::uint32_t alu_status = 0x43f;
  require((cpu.state().system[6].value & alu_status) == 8);
  static_cast<void>(cpu.step());
  ++fixture.dsp_steps;
  constexpr std::uint32_t loop_pc = 0x8c04d;
  require(cpu.state().pc == loop_pc && fixture.dsp_steps == total + 1);
  require(cpu.state().data[0][2].value == (std::uint64_t{count / 2} << 8));
  require(cpu.state().system[1].value == count); // Preserve the odd-count test input.
  constexpr std::uint32_t shifter_status = 0x3800;
  require((cpu.state().system[6].value & (alu_status | shifter_status)) == 8);
}

void dsp_instructions(Fixture &fixture, lead_a1::Sharc &cpu, unsigned int count) {
  for (unsigned int index = 0; index < count; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
}

void runtime_words(Fixture &fixture,
                   lead_a1::Sharc &cpu,
                   const std::filesystem::path &spec,
                   HeaderInput input,
                   std::uint32_t source,
                   unsigned int words) {
  if (!fixture.runtime || words == 0 || words > 3) {
    throw std::logic_error("Missing runtime SPI or invalid short reference transfer");
  }
  auto &runtime = fixture.runtime->device;
  constexpr std::uint32_t receive_buffer = 0x92003;
  require(runtime.state().serial.remaining == words && runtime.state().occupied == 0 &&
          runtime.state().serial.next_word == receive_buffer);
  const auto transmitted = fixture.transmitted.size();
  const auto grants = fixture.dma_grants.size();
  constexpr unsigned int call_limit = 20000;
  static_cast<void>(call(fixture,
                         spec,
                         input.routine,
                         {input.endpoint, fixture.dsp_channel, source, words},
                         call_limit));
  require(fixture.transmitted.size() == transmitted + (std::size_t{words} * 2));
  require(fixture.dma_grants.size() == grants + 1 && fixture.dma_grants.back() == words);
  for (unsigned int index = 0; index < words; ++index) {
    const auto expected = fixture.memory.read({.address = source + (index * 4), .size = 4});
    require(fixture.dsp_memory.read({.address = receive_buffer + index}) == expected);
    constexpr std::uint64_t halfword = 0xffff;
    const auto serial_position = transmitted + (std::size_t{index} * 2);
    require(fixture.transmitted[serial_position] == (expected & halfword));
    require(fixture.transmitted[serial_position + 1] == (expected >> 16));
  }
  require(runtime.state().serial.remaining == 0 && runtime.state().occupied == 0 &&
          !runtime.state().receive && !runtime.state().overflow);
  require(runtime.state().interrupt_pending);
  constexpr std::uint32_t primary_spi = 0x1000;
  cpu.latch_interrupt(primary_spi); // Explicit owner route; IMASK3 still masks it.
  runtime.acknowledge_interrupt();
}

void runtime_code_word(Fixture &fixture,
                       lead_a1::Sharc &cpu,
                       const std::filesystem::path &spec,
                       HeaderInput input) {
  // Original DO, CALL, receive configuration and busy-poll cycle.
  dsp_instructions(fixture, cpu, 10);
  constexpr std::uint32_t poll = 0x8c038;
  constexpr std::uint32_t body = 0x8c04e;
  constexpr std::uint32_t resume = 0x8c04f;
  constexpr unsigned int polling_steps = 171812;
  require(cpu.state().pc == poll && fixture.dsp_steps == polling_steps);
  const auto loop = cpu.state().count_loop;
  if (!loop) { throw std::logic_error("Missing code-record loop"); }
  require(loop->body == body && loop->end == body + 4 && loop->frame_live);
  const auto iterations = cpu.state().data[0][2].value >> 8;
  require(loop->total == iterations && loop->remaining == iterations);
  constexpr std::uint32_t call_frame = 0x108c04f;
  require(cpu.state().depth == 2 && cpu.state().pc_stack[0] == body &&
          cpu.state().pc_stack[1] == call_frame && cpu.state().system[15].value == 1);
  constexpr std::uint32_t header_bytes = 12;
  const auto source = input.source + header_bytes;
  runtime_words(fixture, cpu, spec, input, source, 1);
  dsp_instructions(fixture, cpu, 5); // Genuine poll/read/RTS.
  require(cpu.state().pc == resume && fixture.dsp_steps == polling_steps + 5);
  require(cpu.state().depth == 1 && cpu.state().pc_stack[0] == body);
  const auto returned_loop = cpu.state().count_loop;
  require(returned_loop && returned_loop->remaining == iterations &&
          cpu.state().loops_empty == false);
  const auto expected = fixture.memory.read({.address = source, .size = 4});
  require(cpu.state().data[0][8].value == (expected << 8));
}

void store_code_word(Fixture &fixture,
                     lead_a1::Sharc &cpu,
                     std::uint32_t address,
                     std::uint64_t expected,
                     bool last) {
  constexpr std::uint32_t resume = 0x8c04f;
  constexpr std::uint64_t halfword = 0xffff;
  require(cpu.state().pc == resume && cpu.state().dag[0][0][0].value == address);
  dsp_instructions(fixture, cpu, 1); // Genuine low short-word read; final pre-pop.
  require(cpu.state().data[0][6].value == ((expected & halfword) << 8));
  require(cpu.state().depth == (last ? 0U : 1U) && cpu.state().loops_empty == last);
  dsp_instructions(fixture, cpu, 1); // Genuine high short-word read.
  require(cpu.state().data[0][7].value == ((expected >> 16) << 8));
  dsp_instructions(fixture, cpu, 1); // Real post-modified store of R6.
  require(fixture.dsp_memory.read({.address = address, .width = lead_a1::SharcWidth::short16}) ==
          (expected & halfword));
  require(cpu.state().dag[0][0][0].value == address + 1);
  dsp_instructions(fixture, cpu, 1); // Store R7 and complete this body iteration.
  require(fixture.dsp_memory.read(
              {.address = address + 1, .width = lead_a1::SharcWidth::short16}) == (expected >> 16));
  require(cpu.state().dag[0][0][0].value == address + 2);
  constexpr std::uint32_t body = 0x8c04e;
  require(cpu.state().pc == (last ? body + 5 : body));
}

void later_code_word(Fixture &fixture,
                     lead_a1::Sharc &cpu,
                     const std::filesystem::path &spec,
                     HeaderInput input,
                     std::uint32_t source) {
  const auto before_loop = cpu.state().count_loop;
  if (!before_loop) { throw std::logic_error("Missing loop before receive CALL"); }
  dsp_instructions(fixture, cpu, 9); // CALL, receive setup and busy poll.
  constexpr std::uint32_t poll = 0x8c038;
  const auto loop = cpu.state().count_loop;
  require(cpu.state().pc == poll && loop && loop->remaining == before_loop->remaining &&
          loop->frame_live);
  require(cpu.state().depth == 2 && cpu.state().loops_empty == false);
  runtime_words(fixture, cpu, spec, input, source, 1);
  dsp_instructions(fixture, cpu, 5);
  constexpr std::uint32_t resume = 0x8c04f;
  require(cpu.state().pc == resume && cpu.state().depth == 1);
}

std::uint32_t reference_word(const Fixture &fixture, std::uint32_t address, unsigned int bytes) {
  require(address >= code && bytes > 0 && bytes <= 4);
  const auto offset = address - code;
  require(std::uint64_t{offset} + bytes <= fixture.reference_image.size());
  std::uint32_t value{};
  for (unsigned int index = 0; index < bytes; ++index) {
    value |= std::to_integer<std::uint32_t>(fixture.reference_image[offset + index]) << (index * 8);
  }
  return value;
}

std::size_t verify_stream_payload(Fixture &fixture, HeaderInput input) {
  std::map<std::uint32_t, std::uint16_t> expected;
  auto cursor = input.source;
  unsigned int records{};
  bool terminal{};
  while (cursor < input.end) {
    const auto tag = reference_word(fixture, cursor, 4);
    const auto count = reference_word(fixture, cursor + 4, 4);
    const auto destination = reference_word(fixture, cursor + 8, 4);
    ++records;
    constexpr std::uint32_t header_bytes = 12;
    constexpr std::uint32_t vectors = 1536;
    if (tag == 0) {
      require(cursor + header_bytes + vectors == input.end);
      terminal = true;
      break;
    }
    require(tag == 1 || tag == 3 || tag == 4);
    const auto cells = tag == 3 ? std::uint64_t{count} : std::uint64_t{count} * 2;
    const auto payload = tag == 1 ? 0 : cells * 2;
    const auto wire_bytes = (payload + 3) & ~std::uint64_t{3};
    require(std::uint64_t{cursor} + header_bytes + wire_bytes <= input.end);
    if (tag != 1) {
      constexpr std::uint32_t short_base = 0x100000;
      constexpr std::uint32_t normal_base = 0x80000;
      constexpr std::uint32_t bank_span = 0x20000;
      std::uint32_t first = destination;
      if (tag == 4) {
        require(destination >= normal_base && destination < short_base);
        const auto offset = destination - normal_base;
        first = short_base + ((offset / bank_span) * bank_span * 2) + ((offset % bank_span) * 2);
      }
      for (std::uint64_t index = 0; index < cells; ++index) {
        const auto cell = static_cast<std::uint32_t>(index);
        expected[first + cell] = static_cast<std::uint16_t>(
            reference_word(fixture, cursor + header_bytes + (cell * 2), 2));
      }
    }
    cursor += header_bytes + static_cast<std::uint32_t>(wire_bytes);
  }
  require(terminal && records == input.records);
  for (const auto &[address, value] : expected) {
    require(fixture.dsp_memory.read({.address = address, .width = lead_a1::SharcWidth::short16}) ==
            value);
  }
  return expected.size();
}

void continuous_stream(Fixture &fixture,
                       lead_a1::Sharc &cpu,
                       const std::filesystem::path &spec,
                       HeaderInput input,
                       std::uint32_t source) {
  require(fixture.cooperative_dsp == nullptr && source < input.end &&
          (input.end - source) % 4 == 0);
  const auto words = (input.end - source) / 4;
  constexpr unsigned int maximum_words = 65536;
  constexpr unsigned int steps_per_word_limit = 512;
  constexpr unsigned int setup_limit = 20000;
  require(words <= maximum_words);
  const auto limit = setup_limit + (steps_per_word_limit * words);
  bool stopped{};
  fixture.cooperative_dsp = &cpu;
  try {
    // One unchanged ARM call, select held through the remaining stream.
    // Explicit functional interleaving: one DSP instruction per ARM instruction.
    static_cast<void>(call(
        fixture, spec, input.routine, {input.endpoint, fixture.dsp_channel, source, words}, limit));
  } catch (const std::exception &error) {
    fixture.cooperative_dsp = nullptr;
    const std::string message(error.what());
    require(message.find("native48 pc=0x8c08e") != std::string::npos);
    require(message.find("deferred arithmetic-loop fetch/branch not qualified") !=
            std::string::npos);
    stopped = true;
  }
  fixture.cooperative_dsp = nullptr;
  constexpr std::uint32_t frontier = 0x8c08e;
  require(stopped && cpu.state().pc == frontier && !fixture.dsp_memory.active());
  require(cpu.state().depth == 1 && !cpu.state().count_loop && cpu.state().loops_empty == false);
  const auto &state = cpu.state();
  require(!state.interrupt && !state.idle_pc);
  if (!state.arithmetic_loop) { throw std::logic_error("Missing original arithmetic DO"); }
  const auto &active = *state.arithmetic_loop;
  constexpr std::uint32_t loop_start = 0x8c003;
  constexpr std::uint32_t loop_end = 0x8c004;
  require(active.body == loop_start && active.end == loop_end && active.termination == 0 &&
          active.saved_depth == 0 && active.kind == lead_a1::SharcArithmeticKind::multiple &&
          active.phase == lead_a1::SharcArithmeticPhase::deferred);
  require(cpu.state().pc_stack[0] == loop_start);
  constexpr std::uint32_t primary_mask = 0x1003;
  require(cpu.state().system[11].value == primary_mask &&
          cpu.state().effective[11] == cpu.state().system[11]);
  require(cpu.state().system[10].value == 0 && cpu.state().effective[10] == cpu.state().system[10]);
  constexpr std::uint32_t full32 = 0xffffffff;
  require(state.cache.valid == (lead_a1::SharcKnown32{.known = full32}) &&
          !state.cache.pending_flush);
  constexpr std::uint32_t saved_instruction = 0x8c030;
  constexpr std::uint64_t template_value = 0xb16b000000;
  require(cpu.state().dag[0][0][8].value == saved_instruction);
  require(cpu.state().data[0][11].value == template_value);
  constexpr std::uint64_t original_control = 0x400;
  require(cpu.state().data[0][9].value == original_control &&
          cpu.state().data[0][9] == cpu.state().data[0][12]);
  constexpr std::uint32_t self_modify = 0x8c004;
  require(cpu.state().dag[0][0][12].value == self_modify);
  constexpr std::uint32_t widened_control = 0x204;
  const auto control = fixture.control.device.state();
  require(control.control == widened_control && control.effective == widened_control &&
          !control.delayed);
  constexpr std::uint32_t alu_flags = 0x43f;
  require((cpu.state().system[6].value & alu_flags) == 0 &&
          (cpu.state().system[6].known & alu_flags) == alu_flags);
  constexpr std::uint32_t final_vectors_bytes = 1536;
  constexpr std::uint32_t header_bytes = 12;
  const auto header = input.end - final_vectors_bytes - header_bytes;
  constexpr std::uint32_t high_half = 0xffff0000;
  // Header DMA at NW92003..5 aliases PM8c002..3. PM8c003 contains the
  // second header word's high half and the complete third word, not old code.
  constexpr unsigned int high_word_shift = 32;
  const auto expected_px =
      (std::uint64_t{reference_word(fixture, header + 8, 4)} << high_word_shift) |
      (reference_word(fixture, header + 4, 4) & high_half);
  constexpr std::uint64_t all_bits = 0xffffffffffffffff;
  require(cpu.state().px.value == expected_px && cpu.state().px.known == all_bits);
  if (!fixture.runtime) { throw std::logic_error("Missing cooperative runtime SPI"); }
  const auto runtime = fixture.runtime->device.state();
  constexpr std::uint32_t vector_destination = 0x92000;
  constexpr unsigned int vector_words = 384;
  require(!runtime.overflow && runtime.serial.next_word == vector_destination &&
          runtime.serial.remaining == vector_words && runtime.modifier == 1);
  require(state.data[0][1].value == std::uint64_t{vector_destination} * 256 &&
          state.data[0][2].value == std::uint64_t{vector_words} * 256);
  const auto cells = verify_stream_payload(fixture, input);
  std::cout << "Cooperative original ARM/DSP transfer: " << input.records << " records, " << cells
            << " final payload cells, " << fixture.dsp_steps
            << " committed DSP instructions; vector DMA armed, deferred branch frontier\n"
            << std::flush;
}

void next_record(Fixture &fixture,
                 lead_a1::Sharc &cpu,
                 const std::filesystem::path &spec,
                 HeaderInput input,
                 std::uint32_t source,
                 bool main_bundle) {
  dsp_instructions(fixture, cpu, 2); // Even-count test and return to header loop.
  constexpr std::uint32_t header_loop = 0x8c015;
  require(cpu.state().pc == header_loop && cpu.state().depth == 0);
  dsp_instructions(fixture, cpu, 10); // Original three-word receive setup/poll.
  constexpr std::uint32_t poll = 0x8c038;
  require(cpu.state().pc == poll);
  runtime_words(fixture, cpu, spec, input, source, 3);
  dsp_instructions(fixture, cpu, 10); // Poll/read/RTS and native header reads.
  constexpr std::uint32_t dispatch = 0x8c01b;
  require(cpu.state().pc == dispatch && cpu.state().depth == 0);
  const auto tag = cpu.state().data[0][0].value >> 8;
  const auto count = cpu.state().data[0][2].value >> 8;
  constexpr std::uint64_t table_address = 0x92180;
  require(cpu.state().data[0][3].value == (table_address << 8));
  if (!main_bundle) {
    constexpr unsigned int count0 = 420;
    constexpr unsigned int count1 = 580;
    require(tag == 1 && count == (fixture.dsp_channel == 0 ? count0 : count1));
    dsp_instructions(fixture, cpu, 2); // Original tag1 skips this declaration.
    require(cpu.state().pc == header_loop && !cpu.state().count_loop);
    constexpr std::uint32_t header_bytes = 12;
    continuous_stream(fixture, cpu, spec, input, source + header_bytes);
    return;
  }
  constexpr unsigned int table_words = 27;
  require(tag == 4 && count == table_words);
  dsp_instructions(fixture, cpu, 9); // Select tag4 and copy R3 into I0.
  constexpr std::uint32_t setup = 0x8c05a;
  require(cpu.state().pc == setup && cpu.state().dag[0][0][0].value == table_address);
  constexpr std::uint32_t header_bytes = 12;
  continuous_stream(fixture, cpu, spec, input, source + header_bytes);
}

void runtime_code_record(Fixture &fixture,
                         lead_a1::Sharc &cpu,
                         const std::filesystem::path &spec,
                         HeaderInput input) {
  const auto count = cpu.state().system[1].value;
  const auto iterations = count / 2;
  const auto destination = cpu.state().dag[0][0][0].value;
  constexpr unsigned int main_count = 274;
  constexpr unsigned int alternate_count = 268;
  require(count == main_count || count == alternate_count);
  constexpr std::uint32_t header_bytes = 12;
  const auto payload = input.source + header_bytes;
  runtime_code_word(fixture, cpu, spec, input); // Retain the171817 first-word oracle.
  for (unsigned int word = 0; word < iterations; ++word) {
    const auto source = payload + (word * 4);
    if (word != 0) { later_code_word(fixture, cpu, spec, input, source); }
    const auto expected = fixture.memory.read({.address = source, .size = 4});
    store_code_word(fixture, cpu, destination + (word * 2), expected, word + 1 == iterations);
  }
  constexpr unsigned int prefix = 171803;
  constexpr unsigned int instructions_per_word = 18;
  require(fixture.dsp_steps == prefix + (instructions_per_word * iterations));
  require(!cpu.state().count_loop && cpu.state().loops_empty == true && cpu.state().depth == 0);
  require(cpu.state().system[1].value == count);
  for (unsigned int index = 0; index < count; ++index) {
    const auto expected = fixture.memory.read({.address = payload + (index * 2), .size = 2});
    require(fixture.dsp_memory.read({.address = destination + index,
                                     .width = lead_a1::SharcWidth::short16}) == expected);
  }
  for (const auto address : {destination - 1, destination + count}) {
    require(fixture.dsp_memory.read({.address = address, .width = lead_a1::SharcWidth::short16}) ==
            0);
  }
  next_record(fixture, cpu, spec, input, payload + (count * 2), count == main_count);
}

void runtime_header(Fixture &fixture,
                    lead_a1::Sharc &cpu,
                    const std::filesystem::path &spec,
                    HeaderInput input) {
  const auto &boot = fixture.dsp;
  if (!boot) { throw std::logic_error("Missing completed SHARC boot fixture"); }
  fixture.runtime.emplace(boot->state(), fixture.dsp_steps);
  constexpr std::uint32_t dma_index = 0x1080;
  constexpr std::uint32_t header_address = 0x92003;
  constexpr std::uint32_t receiving = 0x8007;
  fixture.dsp_memory.map_io({.first_word = dma_index, .words = 5}, *fixture.runtime);
  constexpr std::uint32_t poll = 0x8c038;
  constexpr unsigned int poll_instructions = 171781;
  for (unsigned int index = 0; index < 7; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
  require(cpu.state().pc == poll && fixture.dsp_steps == poll_instructions);
  auto &runtime = fixture.runtime->device;
  require(runtime.state().serial.next_word == header_address &&
          runtime.state().serial.remaining == 3);
  require(runtime.state().modifier == 1 && runtime.dma_request() == 0);
  const auto &events = fixture.runtime->events;
  require(events.size() == 4 && events[0].write && events[0].offset == 4 && events[0].value == 1);
  require(events[1].write && events[1].offset == 0 && events[1].value == header_address);
  require(events[2].write && events[2].offset == 8 && events[2].value == 3);
  require(!events[3].write && events[3].offset == 16 && events[3].value == receiving);
  const auto transmitted = fixture.transmitted.size();
  constexpr unsigned int call_limit = 20000;
  static_cast<void>(call(fixture,
                         spec,
                         input.routine,
                         {input.endpoint, fixture.dsp_channel, input.source, 3},
                         call_limit));
  require(fixture.transmitted.size() == transmitted + 6);
  require(fixture.dma_grants.size() == 1 && fixture.dma_grants.front() == 3);
  require(runtime.state().serial.remaining == 0 &&
          runtime.state().serial.next_word == header_address + 3);
  require(runtime.state().occupied == 0 && !runtime.state().receive && !runtime.state().overflow);
  require(runtime.state().interrupt_pending && !runtime.state().serial.selected);
  constexpr std::uint32_t primary_spi = 0x1000;
  cpu.latch_interrupt(primary_spi); // Explicit HWR default P1I route; IMASK still3.
  runtime.acknowledge_interrupt();
  std::array<std::uint32_t, 3> expected{};
  constexpr std::uint32_t halfword_mask = 0xffff;
  for (unsigned int index = 0; index < expected.size(); ++index) {
    expected[index] = static_cast<std::uint32_t>(
        fixture.memory.read({.address = input.source + (index * 4), .size = 4}));
    require(fixture.dsp_memory.read({.address = header_address + index}) == expected[index]);
    const auto halfword = transmitted + (std::size_t{index} * 2);
    require(fixture.transmitted[halfword] == (expected[index] & halfword_mask));
    require(fixture.transmitted[halfword + 1] == (expected[index] >> 16));
  }
  // Genuine polling, header reads, return and the first tag-dispatch instruction.
  require(expected[0] != 0);
  constexpr unsigned int dispatch_instructions = 10;
  for (unsigned int index = 0; index < dispatch_instructions; ++index) {
    static_cast<void>(cpu.step());
    ++fixture.dsp_steps;
  }
  constexpr std::uint32_t arithmetic_pc = 0x8c01b;
  constexpr unsigned int total = 171791;
  require(cpu.state().pc == arithmetic_pc && fixture.dsp_steps == total);
  require(cpu.state().data[0][8].value == (std::uint64_t{expected[0]} << 8));
  require(cpu.state().data[0][2].value == (std::uint64_t{expected[1]} << 8));
  require(cpu.state().data[0][3].value == (std::uint64_t{expected[2]} << 8));
  require(cpu.state().data[0][0].value == (std::uint64_t{expected[0]} << 8));
  require(cpu.state().depth == 0 && cpu.state().system[10].value == primary_spi);
  require(cpu.state().effective[11].value == 3 && events.size() == 5);
  require(!events[4].write && events[4].value == 7 && events[4].offset == 16);
  integer_dispatch(fixture, cpu);
  runtime_code_record(fixture, cpu, spec, input);
}

void kernel_clock_step(Fixture &fixture,
                       lead_a1::Sharc &cpu,
                       lead_a1::SharcFetch *fetch = nullptr) {
  constexpr std::uint32_t bypass = 0x8000;
  const auto events = fixture.clock.events.size();
  const auto step = kernel_instruction(cpu, fetch);
  ++fixture.dsp_steps;
  if (fixture.clock.events.size() == events) {
    const bool bypassed = (fixture.clock.device.state().control & bypass) != 0;
    // Owned lower-bound clock reference: internal instructions retire at least
    // one core clock; pure short-loop bubbles are included. In settled bypass
    // those clocks also guarantee CLKIN time. Skip the PMCTL access itself.
    fixture.clock.device.advance({.core_cycles = step.minimum_core_cycles,
                                  .clkin_cycles = bypassed ? step.minimum_core_cycles : 0});
  }
}

void kernel_clock_setup(Fixture &fixture,
                        lead_a1::Sharc &cpu,
                        KernelEntry entry = KernelEntry::software,
                        lead_a1::SharcFetch *fetch = nullptr) {
  constexpr std::uint32_t flags_entry = 0x8c0b2;
  constexpr unsigned int instruction_limit = 20000;
  constexpr unsigned int instruction_count = 8291;
  while (cpu.state().pc != flags_entry && fixture.dsp_steps < instruction_limit) {
    kernel_clock_step(fixture, cpu, fetch);
  }
  require(cpu.state().pc == flags_entry &&
          fixture.dsp_steps == instruction_count - kernel_entry_offset(entry));
  require(cpu.state().depth == 1 && cpu.state().loops_empty == true && !cpu.state().count_loop);
  constexpr std::uint32_t call_frame = 0x108c008;
  require(cpu.state().pc_stack[0] == call_frame);
  check_clock_transactions(fixture);
  const auto clock = fixture.clock.device.state();
  constexpr std::uint32_t expected_control = 0x40012;
  require(clock.control == expected_control && !clock.pending_dividers && clock.pll_remaining == 0);
  constexpr std::uint32_t final_multiplier = 18;
  const auto rates = fixture.clock.device.rates();
  require((rates.core == lead_a1::SharcClockRatio{.numerator = final_multiplier}));
  require((rates.peripheral == lead_a1::SharcClockRatio{.numerator = 9}));
  constexpr std::uint32_t ep_numerator = 36;
  require(
      (rates.external == lead_a1::SharcClockRatio{.numerator = ep_numerator, .denominator = 5}));
}

void clock_setup(Fixture &fixture, const std::filesystem::path &spec, HeaderInput input) {
  constexpr std::uint32_t pmctl = 0x2000;
  constexpr std::uint32_t entry = 0x8c000;
  fixture.dsp_memory.map_io({.first_word = pmctl, .words = 1}, fixture.clock);
  constexpr std::uint32_t sysctl = 0x30024;
  fixture.dsp_memory.map_io({.first_word = sysctl, .words = 1}, fixture.control);
  lead_a1::Sharc cpu(
      fixture.dsp_memory, lead_a1::Sharc::reset_reference_214xx(entry), &fixture.control.device);
  kernel_clock_setup(fixture, cpu);
  const auto clock = fixture.clock.device.state();
  flag_setup(fixture, cpu);
  clear_ram(fixture, cpu);
  loader_frontier(fixture, cpu);
  runtime_header(fixture, cpu, spec, input);
  require(fixture.clock.device.state() == clock);
}

struct KernelCase {
  unsigned int part{};
  unsigned int channel{};
};

void kernel_transfer(std::span<const std::byte> image,
                     const std::filesystem::path &spec,
                     KernelCase selected) {
  const auto [part, channel] = selected;
  constexpr std::array<std::array<std::uint32_t, 2>, 2> offsets{
      {{0x2c6d78, 0x2ab0f8}, {0x71bc8, 0x701d8}}};
  constexpr std::array<std::array<std::uint32_t, 2>, 2> lengths{{{114112, 113788}, {11476, 6636}}};
  constexpr std::array<std::array<unsigned int, 2>, 2> records{{{608, 600}, {26, 21}}};
  constexpr unsigned int kernel_bytes = 1536;
  constexpr unsigned int kernel_words = 384;
  constexpr unsigned int instruction_bytes = 6;
  constexpr std::uint32_t reset_word = 0x8c000;
  constexpr std::uint32_t destination = 0x92000;
  Fixture fixture(image, placements[part]);
  const auto endpoint = factory(fixture, spec, placements[part], false);
  fixture.dsp.emplace(lead_a1::SharcSpiBoot::slave_reference_214xx());
  fixture.dsp_memory.map_2148x_5mbit_ram();
  fixture.dsp_channel = channel;
  fixture.serial_link.emplace(fixture.spi0.device,
                              fixture.gpio.device,
                              fixture.dsp_memory,
                              lead_a1::SpiSharcWiring{.bank = 2,
                                                      .select_pin = 11 + channel,
                                                      .clock_pin = 9,
                                                      .mosi_pin = 10,
                                                      .active_low = true});
  fixture.spi0.events.clear();
  fixture.gpio.events.clear();
  fixture.transmitted.clear();
  constexpr unsigned int limit = 200000;
  static_cast<void>(call(fixture,
                         spec,
                         placements[part].endpoint + write_block_entry,
                         {endpoint, channel, code + offsets[part][channel], kernel_words},
                         limit));
  require(fixture.dsp->entry() == reset_word && fixture.dsp->state().remaining == 0);
  require(!fixture.dsp->state().selected && fixture.dsp->state().bits == 0);
  require(fixture.transmitted.size() == kernel_bytes / 2);
  const auto kernel = image.subspan(offsets[part][channel], kernel_bytes);
  for (unsigned int offset = 0; offset < kernel_bytes; offset += 2) {
    const auto expected = std::to_integer<std::uint32_t>(kernel[offset]) |
                          (std::to_integer<std::uint32_t>(kernel[offset + 1]) << 8);
    require(fixture.transmitted[offset / 2] == expected);
  }
  for (unsigned int offset = 0; offset < kernel_bytes; offset += instruction_bytes) {
    std::uint64_t expected{};
    for (unsigned int index = 0; index < instruction_bytes; ++index) {
      expected |= std::to_integer<std::uint64_t>(kernel[offset + index]) << (index * 8);
    }
    require(fixture.dsp_memory.read({.address = reset_word + (offset / instruction_bytes),
                                     .width = lead_a1::SharcWidth::wide48},
                                    lead_a1::AccessKind::fetch) == expected);
  }
  require(fixture.dsp->state().next_word == destination + kernel_words);
  const auto select = 1U << (11 + channel);
  require(fixture.gpio.events.size() == 2 && fixture.gpio.events[0].value == select &&
          fixture.gpio.events[1].value == select);
  require(fixture.gpio.events.front().offset == gpio_clear &&
          fixture.gpio.events.back().offset == 0x40);
  constexpr std::uint16_t pullup_halfword = 0xffff;
  require(fixture.memory.read({.address = placements[part].scratch, .size = 2}) == pullup_halfword);
  kernel_prefix(fixture.dsp_memory, reset_word);
  clock_setup(fixture,
              spec,
              {.routine = placements[part].endpoint + write_block_entry,
               .endpoint = endpoint,
               .source = code + offsets[part][channel] + kernel_bytes,
               .end = code + offsets[part][channel] + lengths[part][channel],
               .records = records[part][channel]});
  std::cout << "Part " << part << " transport " << channel
            << ": original ARM/SPI first code record stored through native SW reads and indexed "
               "writes; cooperative vector DMA armed, deferred branch frontier\n";
}

void uploader_kernel_words(const Fixture &fixture, unsigned int part) {
  constexpr std::array<std::uint32_t, 2> source{0x2ab0f8, 0x701d8};
  constexpr unsigned int halfwords = 768;
  constexpr std::uint32_t next_word = 0x92180;
  require(fixture.dsp && fixture.dsp->entry() == dsp_reset &&
          fixture.dsp->state().next_word == next_word && fixture.dsp->state().remaining == 0 &&
          !fixture.dsp->state().selected && fixture.transmitted.size() == halfwords);
  for (unsigned int index = 0; index < halfwords; ++index) {
    const auto expected = reference_word(fixture, code + source[part] + (index * 2), 2);
    require(fixture.transmitted[index] == expected);
  }
}

lead_a1::ArmState uploader_wait(Fixture &fixture, lead_a1::Arm &cpu, std::uint32_t poll) {
  constexpr unsigned int limit = 200000;
  unsigned int steps{};
  while (cpu.state().registers[15] != poll && steps < limit) {
    require(!cpu.step().exception);
    fixture.progress();
    ++steps;
  }
  require(steps < limit && cpu.state().registers[15] == poll);
  const auto before = cpu.state();
  const auto gpio = fixture.gpio.device.state();
  const auto spi = fixture.spi0.device.state();
  const auto events = fixture.gpio.events.size();
  try {
    static_cast<void>(cpu.step());
  } catch (const std::exception &error) {
    const std::string reason(error.what());
    require(reason.find("Unknown GPIO synchronized input pins") != std::string::npos &&
            reason.find("1e2604a") != std::string::npos && cpu.state() == before &&
            fixture.gpio.device.state() == gpio && fixture.spi0.device.state() == spi &&
            fixture.gpio.events.size() == events);
    fixture.memory.begin_instruction(); // A failed guest read must have closed its transaction.
    fixture.memory.abort_instruction();
    return before;
  }
  throw std::runtime_error("Original uploader accepted unknown readiness input");
}

void uploader_flag_handshake(
    Fixture &fixture, lead_a1::Arm &arm, lead_a1::Sharc &dsp, std::uint32_t poll, bool paired) {
  // Explicit software-entry peer: its reset-input FLAG directions are observed,
  // but it executes no instruction and receives no fabricated boot frame.
  lead_a1::SharcMemory idle_memory;
  lead_a1::Sharc idle(idle_memory, lead_a1::Sharc::reset_reference_214xx(dsp_reset));
  auto idle_expected = idle.state();
  const std::array dsps{&dsp, &idle};
  const auto participants = std::span(dsps).first(paired ? 2U : 1U);
  std::vector<lead_a1::ProcessorWire> wires{{.bank = 3, .pin = 2, .dsp = 0, .flag = 0},
                                            {.bank = 3, .pin = 3, .dsp = 0, .flag = 1}};
  if (paired) {
    wires.push_back({.bank = 3, .pin = 0, .dsp = 1, .flag = 0});
    wires.push_back({.bank = 3, .pin = 1, .dsp = 1, .flag = 1});
  }
  constexpr std::uint16_t paired_unconnected = 0xfff0;
  fixture.gpio.device.sample(3, {.known = paired ? paired_unconnected : uploader_unconnected});
  if (paired) {
    lead_a1::ProcessorLinks unknown(fixture.gpio.device, participants, wires);
    unknown.sample();
    constexpr std::uint16_t missing_peer = 0xfffd;
    require(fixture.gpio.device.state().banks[3].input ==
                (lead_a1::GpioSample{.value = 8, .known = missing_peer}) &&
            idle.state().flag_inputs == (lead_a1::SharcKnown32{.known = 1}));
    static_cast<void>(uploader_wait(fixture, arm, poll)); // Same real LDRH still rejects bit1.
    // Explicit owned weak reference inputs, not measured Nord resistors.
    wires[1].pull = false;
    wires[3].pull = false;
  }
  lead_a1::ProcessorLinks links(fixture.gpio.device, participants, wires);
  links.sample();
  require(dsp.state().flag_inputs == (lead_a1::SharcKnown32{.value = 2, .known = 3}) &&
          fixture.gpio.device.state().banks[3].input ==
              (lead_a1::GpioSample{.value = 8, .known = all_gpio_bits}));
  if (paired) {
    idle_expected.flag_inputs = {.known = 3};
    require(idle.state() == idle_expected &&
            links.snapshot().levels[1] == (lead_a1::ProcessorWireLevel{.high = 2, .level = true}) &&
            links.snapshot().levels[3] == (lead_a1::ProcessorWireLevel{.level = false}));
  }
  for (unsigned int instruction = 0; instruction < 3; ++instruction) {
    require(!arm.step().exception);
    fixture.progress();
    links.sample();
  }
  constexpr std::uint32_t zero_flag = 0x40000000;
  require(arm.state().registers[15] == poll + 12 && arm.state().registers[1] == 8 &&
          (arm.state().cpsr & zero_flag) == 0 && dsp.state().pc == dsp_ready_return);
  if (paired) { require(idle.state() == idle_expected); }
}

struct ScheduledReference {
  // Explicit owned software-entry latch and instruction-order cadence inputs.
  // Neither is a qualified physical reset/clock reference.
  std::optional<bool> latch;
  std::uint64_t dsp_period{1};
};

struct ScheduledUploader {
  Fixture &fixture;
  lead_a1::Arm &arm;
  lead_a1::Sharc &dsp;
  lead_a1::ProcessorLinks &links;
  ScheduledReference reference;
  lead_a1::BoardScheduler scheduler{{.sources = {{.next = 0, .priority = 1}, {.next = 0}}}};
  std::uint64_t arm_steps{};

  bool dispatch(std::uint32_t poll) {
    const auto claimed = scheduler.claim();
    if (!claimed || claimed->retired) {
      throw std::runtime_error("Missing unretired uploader event");
    }
    const auto event = claimed->event;
    if (event.source == 0) {
      if (!reference.latch && arm.state().registers[15] == poll &&
          fixture.gpio.device.state().banks[3].input.known != all_gpio_bits) {
        const auto before = scheduler.state();
        const auto ticks = fixture.ticks;
        static_cast<void>(uploader_wait(fixture, arm, poll)); // Execute and diagnose the real LDRH.
        require(scheduler.state() == before && scheduler.claim() == claimed &&
                fixture.ticks == ticks);
        return false; // No later DSP/MCU event may pass this unresolved causal frontier.
      }
      require(!arm.step().exception);
      ++arm_steps;
      scheduler.retire(event);
      fixture.progress();
    } else {
      constexpr unsigned int clock_prefix = 8291;
      if (fixture.dsp_steps < clock_prefix) {
        kernel_clock_step(fixture, dsp);
      } else {
        static_cast<void>(dsp.step());
        ++fixture.dsp_steps;
      }
      scheduler.retire(event);
    }
    links.sample();
    scheduler.complete(event, event.timestamp + (event.source == 0 ? 1 : reference.dsp_period));
    return true;
  }
};

void check_scheduled_polls(const ScheduledUploader &run, std::size_t first, std::uint64_t ticks) {
  constexpr std::uint32_t gpio_input_halfword = 0x4a;
  constexpr std::uint64_t direction_effect = 8294;
  constexpr std::uint64_t ready_effect = 171758;
  const auto effect = run.reference.latch == false ? ready_effect : direction_effect;
  const auto arrival = (effect - 1) * run.reference.dsp_period;
  const auto read_time = ((arrival + 2) / 3) * 3; // Actual LDRH/TST/BEQ loop, ARM period1.
  const bool stopped = !run.reference.latch;
  const auto frontier = read_time + (stopped ? 0 : 2);
  const auto reads = (read_time / 3) + (stopped ? 0 : 1);
  require(run.scheduler.state().frontier == frontier &&
          run.fixture.dsp_steps == (frontier / run.reference.dsp_period) + 1 &&
          run.arm_steps == frontier + (stopped ? 0 : 1));
  constexpr std::uint32_t unknown_pc = 0x8c0b7;
  constexpr std::uint32_t early_high_pc = 0x8c0b8;
  constexpr std::array<std::uint32_t, 2> initialized_pcs{0x8c00c, 0x8c009};
  auto expected_pc = unknown_pc;
  if (run.reference.latch) {
    expected_pc =
        *run.reference.latch ? early_high_pc : initialized_pcs[run.reference.dsp_period - 1];
  }
  require(run.dsp.state().pc == expected_pc);
  require(run.fixture.gpio.events.size() == first + reads &&
          run.fixture.ticks == ticks + run.arm_steps);
  for (std::uint64_t index = 0; index < reads; ++index) {
    const auto &event = run.fixture.gpio.events[first + index];
    require(!event.write && event.width == 2 && event.offset == gpio_input_halfword &&
            event.value == (!stopped && index + 1 == reads ? 8 : 0) &&
            event.instruction == ticks + (index * 3));
  }
  if (stopped) {
    const auto &state = run.scheduler.state();
    require(state.active && !state.active->retired && state.active->event.source == 0 &&
            state.active->event.timestamp == frontier && state.sources[1].next > frontier);
    constexpr std::uint16_t missing_ready = 0xfff7;
    require(run.fixture.gpio.device.state().banks[3].input ==
            (lead_a1::GpioSample{.known = missing_ready}));
  } else {
    constexpr std::uint32_t zero_flag = 0x40000000;
    require(!run.scheduler.state().active && run.arm.state().registers[1] == 8 &&
            (run.arm.state().cpsr & zero_flag) == 0);
  }
}

void scheduled_uploader_handshake(Fixture &fixture,
                                  lead_a1::Arm &arm,
                                  lead_a1::Sharc &dsp,
                                  std::uint32_t poll,
                                  ScheduledReference reference) {
  const KernelClearReference clear_reference(fixture);
  lead_a1::SharcMemory idle_memory;
  lead_a1::Sharc idle(idle_memory, lead_a1::Sharc::reset_reference_214xx(dsp_reset));
  auto idle_expected = idle.state();
  const std::array dsps{&dsp, &idle};
  lead_a1::ProcessorLinks links(fixture.gpio.device,
                                dsps,
                                {{.bank = 3, .pin = 2, .dsp = 0, .flag = 0},
                                 {.bank = 3, .pin = 3, .dsp = 0, .flag = 1, .pull = false},
                                 {.bank = 3, .pin = 0, .dsp = 1, .flag = 0},
                                 {.bank = 3, .pin = 1, .dsp = 1, .flag = 1, .pull = false}});
  constexpr std::uint16_t unconnected = 0xfff0;
  fixture.gpio.device.sample(3, {.known = unconnected});
  links.sample();
  require(fixture.gpio.device.state().banks[3].input ==
              (lead_a1::GpioSample{.known = all_gpio_bits}) &&
          !fixture.spi0.device.next_event() && !fixture.due);
  const auto ticks = fixture.ticks;
  const auto first = fixture.gpio.events.size();
  ScheduledUploader run{
      .fixture = fixture, .arm = arm, .dsp = dsp, .links = links, .reference = reference};
  constexpr unsigned int limit = 600000;
  unsigned int dispatched{};
  while (arm.state().registers[15] != poll + 12 && dispatched < limit) {
    if (!run.dispatch(poll)) { break; }
    ++dispatched;
  }
  require(dispatched < limit &&
          (reference.latch.has_value() == (arm.state().registers[15] == poll + 12)));
  check_scheduled_polls(run, first, ticks);
  check_clock_transactions(fixture);
  idle_expected.flag_inputs = {.known = 3};
  require(idle.state() == idle_expected && fixture.control.events.empty() &&
          fixture.control.device.state().effective == 4);
  const auto nets = links.snapshot();
  if (reference.latch) {
    require(nets.levels[1] == (lead_a1::ProcessorWireLevel{.high = 2, .level = true}));
  } else {
    require(nets.levels[1] ==
            (lead_a1::ProcessorWireLevel{.unresolved = 2, .level = std::nullopt}));
  }
  clear_reference.check_preserved(fixture);
  if (reference.latch == false) { clear_reference.check(fixture); }
  std::string_view latch = "unknown";
  if (reference.latch) { latch = *reference.latch ? "HIGH" : "LOW"; }
  std::cout << "Scheduled software-entry reference: initial FLAG1=" << latch
            << " DSP period=" << reference.dsp_period << " DSP instructions=" << fixture.dsp_steps
            << " ARM instructions=" << run.arm_steps
            << " frontier=" << run.scheduler.state().frontier << " DSP PC=" << std::hex
            << dsp.state().pc << std::dec
            << (reference.latch ? " first wait exited" : " missing-input frontier retained")
            << '\n';
}

void original_uploader_handshake(std::span<const std::byte> image,
                                 const std::filesystem::path &spec,
                                 unsigned int part,
                                 bool paired = false,
                                 std::optional<ScheduledReference> scheduled = {}) {
  constexpr std::array<std::uint32_t, 2> entries{0xc01348b8, 0xc00051cc};
  constexpr std::array<std::uint32_t, 2> polls{0xc0134948, 0xc000525c};
  Fixture fixture(image, placements[part]);
  const auto endpoint = factory(fixture, spec, placements[part], false);
  fixture.dsp.emplace(lead_a1::SharcSpiBoot::slave_reference_214xx());
  fixture.dsp_channel = 1;
  fixture.dsp_memory.map_2148x_5mbit_ram();
  fixture.serial_link.emplace(
      fixture.spi0.device,
      fixture.gpio.device,
      fixture.dsp_memory,
      lead_a1::SpiSharcWiring{
          .bank = 2, .select_pin = 12, .clock_pin = 9, .mosi_pin = 10, .active_low = true});
  fixture.gpio.events.clear();
  fixture.transmitted.clear();
  lead_a1::ArmState initial;
  initial.cpsr = uploader_status;
  constexpr std::uint32_t marker = 0x11223300;
  for (unsigned int reg = 0; reg < 13; ++reg) { initial.registers[reg] = marker + reg; }
  initial.registers[0] = endpoint;
  initial.registers[13] = stack;
  initial.registers[14] = sentinel;
  initial.registers[15] = entries[part];
  lead_a1::Arm arm(fixture.memory, spec, initial, profile());
  const auto waiting = uploader_wait(fixture, arm, polls[part]);
  uploader_kernel_words(fixture, part);
  constexpr std::uint32_t input = 0x01e2604a;
  constexpr std::uint16_t direction = 0xfffa;
  require(waiting.registers[2] == input &&
          fixture.gpio.device.state().banks[3].direction == direction &&
          fixture.gpio.device.state().banks[3].output == 0 && waiting.registers[5] == endpoint);
  std::vector<std::uint64_t> clears;
  for (const auto &event : fixture.gpio.events) {
    if (event.write && event.offset == uploader_clear) {
      require(event.width == 2);
      clears.push_back(event.value);
    }
  }
  require(clears == std::vector<std::uint64_t>{4, 1});
  fixture.dsp_memory.map_io({.first_word = 0x2000, .words = 1}, fixture.clock);
  fixture.dsp_memory.map_io({.first_word = dsp_sysctl, .words = 1}, fixture.control);
  auto dsp_initial = lead_a1::Sharc::reset_reference_214xx(dsp_reset);
  if (scheduled && scheduled->latch) {
    constexpr std::uint32_t flag1_level = 4;
    dsp_initial.system[5].known |= flag1_level;
    if (*scheduled->latch) { dsp_initial.system[5].value |= flag1_level; }
    dsp_initial.effective[5] = dsp_initial.system[5];
  }
  lead_a1::Sharc dsp(fixture.dsp_memory, dsp_initial, &fixture.control.device);
  if (scheduled) {
    scheduled_uploader_handshake(fixture, arm, dsp, polls[part], *scheduled);
  } else {
    kernel_clock_setup(fixture, dsp);
    flag_setup(fixture, dsp);
    clear_ram(fixture, dsp);
    uploader_flag_handshake(fixture, arm, dsp, polls[part], paired);
  }
  uploader_kernel_words(fixture, part);
  if (scheduled) { return; }
  std::cout
      << "Part " << part << (paired ? " paired reference pulls" : " legacy single peer")
      << ": original uploader initialized bank3, sent all768 kernel halfwords, "
      << "then original DSP171758-instruction readiness reached actual MCU LDRH/TST/backedge; "
         "candidate logical wires, no full uploader or physical timing claim\n";
}

void initial_boot_kernel_execution(Fixture &fixture,
                                   lead_a1::Sharc &cpu,
                                   lead_a1::SharcFetch &fetch) {
  if (!fixture.runtime || !fixture.runtime->device.interrupt_request()) {
    throw std::runtime_error("Initial original boot requires its real SPI completion event");
  }
  auto &port = fixture.runtime->device;
  const auto completed = port.state();
  constexpr std::uint32_t return_pc = 0x8c005;
  constexpr std::uint32_t vector = 0x8c030;
  constexpr std::uint32_t frame = 0x0208c005;
  constexpr std::uint32_t partial_mask = 0xffffefff;
  const auto held = cpu.state();
  require(held.pc == return_pc && held.idle_pc == dsp_boot_idle &&
          held.spi_boot == lead_a1::SharcSpiBootPhase::idle && held.depth == 0 && !held.interrupt);
  cpu.latch_programmable_interrupt(1);
  const auto entry = cpu.service_boot_interrupt(fetch);
  require(entry && entry->source == 0x1000 && entry->return_pc == return_pc &&
          entry->vector == vector && entry->minimum_core_cycles == 4 &&
          cpu.state().pc_stack[0] == frame && cpu.state().depth == 1 && port.state() == completed &&
          port.interrupt_request());
  port.acknowledge_interrupt();
  const auto first = kernel_instruction(cpu, &fetch); // The actual received vector's RTI.
  ++fixture.dsp_steps;
  require(first.pc == vector && first.next_pc == return_pc && cpu.state().depth == 0 &&
          !cpu.state().spi_boot && !cpu.state().interrupt && cpu.state().pc_stack[0] == frame &&
          cpu.state().system[2].known == partial_mask &&
          cpu.state().system[11].known == partial_mask);
  kernel_clock_setup(fixture, cpu, KernelEntry::spi_boot, &fetch);
  flag_setup(fixture, cpu, KernelEntry::spi_boot, &fetch);
  clear_ram(fixture, cpu, KernelEntry::spi_boot, &fetch);
  constexpr std::uint32_t all_bits = 0xffffffff;
  require(cpu.state().system[2].known == partial_mask &&
          cpu.state().system[11] == (lead_a1::SharcKnown32{.value = 3, .known = all_bits}));
  auto expected = completed;
  expected.interrupt_pending = false;
  require(port.state() == expected);
}

void reset_kernel_transfer(std::span<const std::byte> image,
                           const std::filesystem::path &spec,
                           KernelCase selected,
                           KernelEntry entry = KernelEntry::software) {
  constexpr std::array<std::array<std::uint32_t, 2>, 2> offsets{
      {{0x2c6d78, 0x2ab0f8}, {0x71bc8, 0x701d8}}};
  constexpr unsigned int kernel_words = 384;
  constexpr unsigned int halfwords = 768;
  constexpr unsigned int native_words = 256;
  constexpr unsigned int instruction_bytes = 6;
  constexpr std::uint32_t kernel_destination = 0x92000;
  constexpr std::uint32_t completed_cursor = 0x92180;
  constexpr std::uint32_t port_base = 0x1000;
  constexpr unsigned int port_words = 0x85;
  constexpr std::uint32_t count_register = 0x1082;
  constexpr std::uint32_t control_register = 0x1084;
  const auto part = selected.part;
  const auto channel = selected.channel;
  Fixture fixture(image, placements[part]);
  const auto endpoint = factory(fixture, spec, placements[part], false);
  fixture.runtime.emplace(lead_a1::SharcSpiSlaveBootReference{}, fixture.dsp_steps);
  fixture.complete_spi_port.emplace(fixture.runtime->device);
  fixture.dsp_memory.map_2148x_5mbit_ram();
  fixture.dsp_memory.map_io({.first_word = port_base, .words = port_words},
                            *fixture.complete_spi_port);
  fixture.boot_memory_bus.emplace(fixture.dsp_memory, lead_a1::SharcPeripheralPhase::active);
  fixture.dsp_channel = channel;
  fixture.serial_link.emplace(fixture.spi0.device,
                              fixture.gpio.device,
                              fixture.dsp_memory,
                              lead_a1::SpiSharcWiring{.bank = 2,
                                                      .select_pin = 11 + channel,
                                                      .clock_pin = 9,
                                                      .mosi_pin = 10,
                                                      .active_low = true});
  fixture.connect_peer();
  std::optional<lead_a1::Sharc> cpu;
  std::optional<lead_a1::SharcFetch> fetch;
  if (entry == KernelEntry::spi_boot) {
    fixture.dsp_memory.map_io({.first_word = 0x2000, .words = 1}, fixture.clock);
    fixture.dsp_memory.map_io({.first_word = dsp_sysctl, .words = 1}, fixture.control);
    cpu.emplace(fixture.dsp_memory,
                lead_a1::Sharc::spi_slave_boot_reference_214xx(),
                &fixture.control.device);
    lead_a1::SharcFetchState transport;
    transport.flow = lead_a1::SharcFetchFlow{.next = dsp_boot_idle};
    fetch.emplace(fixture.dsp_memory, transport);
    const auto boot_input = cpu->step_boot_input();
    require(boot_input.pc == dsp_boot_idle && boot_input.next_pc == dsp_boot_start &&
            !cpu->state().interrupt);
  }

  auto &port = fixture.runtime->device;
  require(fixture.dsp_memory.read({.address = count_register}) == kernel_words &&
          port.state().serial.next_word == kernel_destination && !port.interrupt_request());
  fixture.transmitted.clear();
  constexpr unsigned int limit = 200000;
  static_cast<void>(call(fixture,
                         spec,
                         placements[part].endpoint + write_block_entry,
                         {endpoint, channel, code + offsets[part][channel], kernel_words},
                         limit));
  require(fixture.transmitted.size() == halfwords && fixture.dma_grants.size() == kernel_words);
  for (unsigned int index = 0; index < halfwords; ++index) {
    require(fixture.transmitted[index] ==
            reference_word(fixture, code + offsets[part][channel] + (index * 2), 2));
  }
  for (unsigned int index = 0; index < kernel_words; ++index) {
    require(fixture.dma_grants[index] == 1 &&
            fixture.dsp_memory.read({.address = kernel_destination + index}) ==
                reference_word(fixture, code + offsets[part][channel] + (index * 4), 4));
  }
  for (unsigned int index = 0; index < native_words; ++index) {
    std::uint64_t expected{};
    for (unsigned int byte = 0; byte < instruction_bytes; ++byte) {
      expected |= std::uint64_t{std::to_integer<unsigned int>(
                      image[offsets[part][channel] + (index * instruction_bytes) + byte])}
                  << (byte * 8);
    }
    require(fixture.dsp_memory.read(
                {.address = dsp_reset + index, .width = lead_a1::SharcWidth::wide48}) == expected);
  }
  const auto &state = port.state();
  require(state.serial.remaining == 0 && state.serial.next_word == completed_cursor &&
          !state.serial.selected && state.serial.bits == 0 && state.occupied == 0 &&
          !state.receive && !state.overflow && state.burst_remaining == 0 && state.control == 7 &&
          state.port_control == lead_a1::sharc_spi_boot_control && state.interrupt_pending &&
          port.interrupt_request() && fixture.dsp_steps == 0 && !fixture.dsp &&
          fixture.cooperative_dsp == nullptr);
  require(fixture.dsp_memory.read({.address = count_register}) == 0 &&
          fixture.dsp_memory.read({.address = control_register}) == 7 && port.interrupt_request());
  if (!fixture.other_receiver) { throw std::logic_error("Missing original shared SPI peer"); }
  const auto &peer = fixture.other_receiver->state();
  require(peer.serial.remaining == kernel_words && peer.serial.next_word == kernel_destination &&
          !peer.serial.selected && peer.serial.clock == true && peer.serial.bits == 0 &&
          peer.serial.shift == 0 && peer.occupied == 0 && !peer.receive && !peer.overflow &&
          !peer.interrupt_pending && !fixture.other_receiver->dma_word_request());
  if (cpu) {
    if (!fetch) { throw std::logic_error("Missing original boot fetch owner"); }
    initial_boot_kernel_execution(fixture, *cpu, *fetch);
    std::cout
        << "Part " << part << " transport " << channel
        << ": real initial boot DMA/P1I/original RTI, then171754 original instructions through "
           "clock/FLAG/RAM initialization; partial automatic-unmask readback, no full boot claim\n";
    return;
  }
  std::cout << "Part " << part << " transport " << channel
            << ": one SPI slave-boot port received all768 original MCU halfwords, "
               "committed384 actual IOD0 words and retained initial completion IRQ; "
               "shared peer unchanged, no DSP activation/return-frame claim\n";
}

lead_a1::SharcState paired_boot_state(std::optional<bool> latch) {
  auto state = lead_a1::Sharc::spi_slave_boot_reference_214xx();
  if (latch) {
    constexpr std::uint32_t flag1_level = 4;
    state.system[5].known |= flag1_level;
    if (*latch) { state.system[5].value |= flag1_level; }
    state.effective[5] = state.system[5];
  }
  return state;
}

struct PairedKernel {
  static constexpr lead_a1::SharcIoMapping spi_window{.first_word = 0x1000, .words = 0x85};
  lead_a1::SharcMemory &memory;
  lead_a1::SharcSpi &spi;
  std::uint64_t clocks{};
  std::uint64_t instructions{};
  std::uint64_t dma_words{};
  std::uint64_t ram_holds{};
  Recorded<lead_a1::SharcClock> clock{
      lead_a1::SharcClockReference{.configuration = 0, .input_stable = true, .reset_settled = true},
      clocks};
  lead_a1::SharcControl control{true};
  lead_a1::SharcMemory peripheral;
  lead_a1::SharcSpiPort spi_port;
  lead_a1::SharcIopBridge bridge;
  lead_a1::SharcMemoryBus bus;
  lead_a1::Sharc cpu;
  lead_a1::SharcFetch fetch;
  unsigned int entry_wait{};
  bool ram_done{};
  bool core_done{};
  bool interval_done{};
  bool pmctl_done{};
  bool peripheral_done{};
  std::optional<lead_a1::SharcAccess> ram_hold;
  std::size_t clock_events{};

  [[nodiscard]] static lead_a1::SharcFetchState frontend() {
    lead_a1::SharcFetchState state;
    state.flow = lead_a1::SharcFetchFlow{.next = dsp_boot_idle};
    return state;
  }

  PairedKernel(lead_a1::SharcMemory &ram, lead_a1::SharcSpi &receiver, std::optional<bool> latch)
      : memory(ram),
        spi(receiver),
        spi_port(receiver),
        bridge(ram, peripheral, spi_window),
        bus(ram, lead_a1::SharcPeripheralPhase::active),
        cpu(ram, paired_boot_state(latch), &control),
        fetch(ram, frontend()) {
    memory.map_2148x_5mbit_ram();
    memory.map_io({.first_word = 0x2000, .words = 1}, clock);
    memory.map_io({.first_word = dsp_sysctl, .words = 1}, control);
    peripheral.map_io(spi_window, spi_port);
    memory.map_io(spi_window, bridge);
  }

  [[nodiscard]] std::optional<lead_a1::SharcFetchIopAccess> bridge_access() const {
    const auto word = fetch.state().execute;
    if (!word || !bridge.bound_to(memory, static_cast<std::uint32_t>(word->opcode))) { return {}; }
    return fetch.peripheral_access(cpu);
  }

  [[noreturn]] void ram_conflict(lead_a1::SharcMemoryRequest request) const {
    std::ostringstream message;
    message << "Paired RAM scheduling pc=0x" << std::hex << cpu.state().pc << " word-address=0x"
            << request.access.address
            << " operation=" << (request.kind == lead_a1::AccessKind::write ? "write" : "read")
            << " requester=IO0";
    const auto &pipeline = fetch.state();
    if (!pipeline.execute) {
      const auto mode = fetch.address_pm_request(cpu) ? lead_a1::SharcFetchBus::pm_data
                                                      : lead_a1::SharcFetchBus::available;
      const auto instruction = fetch.instruction_ram_request(cpu, mode);
      message << " instruction-request=";
      if (instruction) {
        message << "0x" << instruction->address;
      } else {
        message << "absent";
      }
    }
    message << " F1=";
    if (pipeline.fetch1) {
      message << "0x" << *pipeline.fetch1;
    } else {
      message << "absent";
    }
    const auto stage = [&](std::string_view name,
                           const std::optional<lead_a1::SharcFetchWord> &word) {
      message << ' ' << name << '=';
      if (word) {
        message << "0x" << word->address;
      } else {
        message << "absent";
      }
    };
    stage("F2", pipeline.fetch2);
    stage("Decode", pipeline.decode);
    stage("Address", pipeline.address);
    stage("Execute", pipeline.execute);
    message << ": active CPU memory arbitration is not qualified";
    throw std::runtime_error(message.str());
  }

  [[nodiscard]] bool core_contends_for_ram(lead_a1::SharcAccess dma) const {
    if (fetch.state().execute) {
      const auto access = bridge_access();
      return !access || !bridge.bound_to(memory, access->address);
    }
    const auto bank = lead_a1::sharc_memory_view(dma).bank;
    const auto data = fetch.data_ram_request(cpu);
    if (data && lead_a1::sharc_memory_view(data->access).bank == bank) { return true; }
    const auto pm_bus = fetch.address_pm_request(cpu) ? lead_a1::SharcFetchBus::pm_data
                                                      : lead_a1::SharcFetchBus::available;
    const auto instruction = fetch.instruction_ram_request(cpu, pm_bus);
    return instruction && lead_a1::sharc_memory_view(*instruction).bank == bank;
  }

  void ram_clock() {
    constexpr auto master = lead_a1::SharcMemoryMaster::io0;
    const auto request = spi.dma_word_request();
    if (bus.state().clocks == clocks) {
      const auto pending = bus.state().pending[0];
      if (pending) {
        require(pending == request);
      } else if (request) {
        bus.request(master, *request);
      }
      bus.advance();
    }
    require(bus.state().clocks == clocks + 1);
    if (const auto grant = bus.grant(master)) {
      const bool wait = cpu.state().spi_boot != lead_a1::SharcSpiBootPhase::idle &&
                        entry_wait == 0 && core_contends_for_ram(grant->access);
      if (wait && fetch.state().execute) { ram_conflict(*grant); }
      spi.service_dma_word(bus);
      if (wait) { ram_hold = grant->access; }
      ++dma_words;
    }
    ram_done = true;
  }

  [[nodiscard]] static bool interrupt_bit(lead_a1::SharcKnown32 word, std::string_view name) {
    constexpr std::uint32_t bit = 0x1000;
    if ((word.known & bit) == 0) {
      throw std::runtime_error("Paired SPI interrupt operation=recognition unknown " +
                               std::string(name));
    }
    return (word.value & bit) != 0;
  }

  bool runtime_interrupt() {
    const auto &state = cpu.state();
    if (state.interrupt || fetch.state().execute ||
        !interrupt_bit(state.effective[10], "IRPTL.P1I") ||
        !interrupt_bit(state.effective[11], "IMASK.P1I") ||
        !interrupt_bit(state.effective[2], "MODE1.IRPTEN")) {
      return false;
    }
    const auto event = cpu.service_interrupt(fetch, {.vector_base = dsp_reset});
    if (!event) { return false; }
    entry_wait = event->minimum_core_cycles - 1;
    return true;
  }

  bool recognize() {
    if (cpu.state().spi_boot == lead_a1::SharcSpiBootPhase::input) {
      require(cpu.step_boot_input().pc == dsp_boot_idle);
      return true;
    }
    if (spi.interrupt_request()) {
      cpu.latch_programmable_interrupt(1);
      spi.acknowledge_interrupt();
    }
    if (cpu.state().spi_boot == lead_a1::SharcSpiBootPhase::idle) {
      const auto event = cpu.service_boot_interrupt(fetch);
      if (event) { entry_wait = event->minimum_core_cycles - 1; }
      return true;
    }
    if (entry_wait != 0) {
      --entry_wait;
      return true;
    }
    return runtime_interrupt();
  }

  void peripheral_clock() {
    if (!pmctl_done) {
      if (clock.events.size() == clock_events) {
        constexpr std::uint32_t bypass = 0x8000;
        clock.device.advance(
            {.core_cycles = 1,
             .clkin_cycles = (clock.device.state().control & bypass) != 0 ? 1U : 0U});
      }
      pmctl_done = true;
    }
    if (!peripheral_done) {
      if (bridge.snapshot().clocks == clocks) {
        bridge.tick();
      } else {
        require(bridge.snapshot().clocks == clocks + 1);
        bridge.retry_due();
      }
      peripheral_done = true;
    }
  }

  void execute() {
    const auto access = bridge_access();
    if (access && bridge.bound_to(memory, access->address)) {
      const bool read = access->operation == lead_a1::AccessKind::read;
      if (!bridge.snapshot().request) {
        bridge.issue({.pc = access->pc,
                      .address = access->address,
                      .operation = access->operation,
                      .delivery_cycles = read ? 8U : 5U});
      }
      if (read) { peripheral_clock(); }
      if (!bridge.ready()) {
        fetch.wait_iop(cpu, bridge);
        return;
      }
    }
    static_cast<void>(cpu.step(fetch));
    ++instructions;
  }

  void advance() {
    if (!interval_done) {
      control.advance_half_pclk(1);
      interval_done = true;
    }
    if (!ram_done) {
      clock_events = clock.events.size();
      ram_clock();
    }
    if (!core_done) {
      if (ram_hold) {
        fetch.wait_ram(cpu, *ram_hold);
        ram_hold.reset();
        ++ram_holds;
        if (fetch.state().execute) { execute(); }
      } else if (!recognize()) {
        if (!fetch.state().execute) {
          const auto request = fetch.address_pm_request(cpu);
          static_cast<void>(fetch.advance_sequenced(
              cpu, request ? lead_a1::SharcFetchBus::pm_data : lead_a1::SharcFetchBus::available));
        }
        if (fetch.state().execute) { execute(); }
      }
      core_done = true;
    }
    peripheral_clock();
    ++clocks;
    ram_done = false;
    core_done = false;
    interval_done = false;
    pmctl_done = false;
    peripheral_done = false;
  }
};

enum class UploadEventKind : std::uint8_t {
  dsp_reset_release,
  boot_idle,
  arm_reset,
  arm_interrupt,
  arm0_entry,
  bootcfg_read,
  ptcmd_read,
  flash_word,
  chip_select,
  serial,
  dma,
  dma_hold,
  boot_irq,
  boot_return,
  ready,
  poll
};

struct UploadEvent {
  std::uint64_t clock;
  unsigned int source;
  UploadEventKind kind;
  std::uint32_t address;
  std::uint64_t value;
  bool operator==(const UploadEvent &) const = default;
};

constexpr std::uint32_t boot_dma_words = 384;
constexpr std::uint32_t header_words = 3;
constexpr std::array<std::uint32_t, 2> first_payload_words{137, 134};
constexpr std::array<std::uint32_t, 2> boot_source{0xc02ab0f8, 0xc00701d8};
constexpr std::uint32_t first_record_exit = 0x8c053;
constexpr std::uint32_t uploader_poll_input = 0x4a;
constexpr std::uint32_t first_block_address = 0x92003;
constexpr std::uint32_t first_ready_pin = 8;
constexpr unsigned int mcu_source = 2;
constexpr std::uint32_t reset_vector = 0xffff0000;
constexpr std::uint32_t arm0_entry = 0xffff0020;
constexpr std::uint32_t shared_base = 0x80000000;
constexpr std::size_t shared_bytes = std::size_t{128} * 1024;
constexpr std::uint32_t rom_base = 0xfffd0000;
constexpr std::size_t rom_bytes = std::size_t{64} * 1024;
constexpr std::uint32_t handoff_line = 0x8001ffe0;
constexpr std::size_t handoff_bytes = 32;
constexpr std::uint32_t ptcmd_offset = 0x120;

using PscSamples = std::array<std::optional<std::uint32_t>, 2>;
using DspReleaseTicks = std::array<std::uint64_t, 2>;

struct ArmSections {
  std::span<const std::byte> shared;
  std::span<const std::byte> local;
};

struct ResetImages {
  std::span<const std::byte> vectors;
  std::span<const std::byte> rom;
  std::span<const std::byte> flash;
  unsigned int flash_controller{};
  std::optional<std::uint16_t> boot_pins;
  PscSamples idle_ptcmd{};
  DspReleaseTicks dsp_release{};
  std::optional<TimerClock> timer_clock;
  std::optional<PanelInputs> panel_inputs;
};

void check_loaded_section(const lead_a1::Memory &memory,
                          std::uint32_t base,
                          std::span<const std::byte> expected) {
  for (std::size_t i = 0; i < expected.size(); ++i) {
    const auto address = base + static_cast<std::uint32_t>(i);
    const auto actual = memory.peek(address);
    if (actual != expected[i]) {
      std::ostringstream out;
      out << "ARM0 handoff " << (actual ? "differs" : "missing byte") << " at 0x" << std::hex
          << address << " before execution at PC 0x" << arm0_entry;
      throw std::runtime_error(out.str());
    }
  }
}

struct PairedUploaderRun {
  Fixture &fixture;
  lead_a1::Arm &arm;
  PairedKernel &first;
  PairedKernel &second;
  lead_a1::ProcessorLinks &links;
  std::optional<DspReleaseTicks> dsp_release;
  lead_a1::BoardScheduler scheduler{{.sources = {{.next = dsp_release ? (*dsp_release)[0] : 0},
                                                 {.next = dsp_release ? (*dsp_release)[1] : 0},
                                                 {.next = 0, .priority = 1}}}};
  std::array<bool, 2> released{!dsp_release, !dsp_release};

  std::vector<UploadEvent> trace;
  std::optional<ArmSections> reset_reference;
  bool entered_arm0{};

  void record(lead_a1::BoardEvent event,
              UploadEventKind kind,
              std::uint32_t address,
              std::uint64_t value) {
    trace.push_back({event.timestamp, event.source, kind, address, value});
  }

  void advance_kernel(lead_a1::BoardEvent event, PairedKernel &kernel) {
    const auto serial_address = kernel.spi.state().serial.next_word;
    const auto words = kernel.dma_words;
    const auto holds = kernel.ram_holds;
    const auto pc = kernel.cpu.state().pc;
    const auto before = kernel.cpu.state().spi_boot;
    kernel.advance();
    if (kernel.dma_words != words) {
      record(event,
             UploadEventKind::dma,
             serial_address,
             kernel.memory.read({.address = serial_address}));
    }
    if (kernel.ram_holds != holds) { record(event, UploadEventKind::dma_hold, pc, serial_address); }
    const auto &after = kernel.cpu.state();
    if (before == lead_a1::SharcSpiBootPhase::input &&
        after.spi_boot == lead_a1::SharcSpiBootPhase::idle) {
      record(event, UploadEventKind::boot_idle, pc, after.pc);
    }
    if (before == lead_a1::SharcSpiBootPhase::idle &&
        after.spi_boot == lead_a1::SharcSpiBootPhase::interrupt) {
      require(after.interrupt && after.interrupt->source == 0x1000 && after.depth == 1);
      const auto frame = after.pc_stack[0];
      if (!frame) { throw std::logic_error("Original SPI boot interrupt frame missing"); }
      record(event, UploadEventKind::boot_irq, after.pc, *frame);
    }
    if (before == lead_a1::SharcSpiBootPhase::interrupt && !after.spi_boot) {
      record(event, UploadEventKind::boot_return, after.pc, 0);
    }
  }

  void record_bootcfg_reads(lead_a1::BoardEvent event, std::size_t first_access) {
    if (!fixture.syscfg) { return; }
    const auto &accesses = fixture.syscfg->events;
    for (std::size_t index = first_access; index < accesses.size(); ++index) {
      const auto &access = accesses[index];
      if (!access.write && syscfg_base + access.offset == bootcfg_address) {
        record(event, UploadEventKind::bootcfg_read, bootcfg_address, access.value);
      }
    }
  }

  void record_ptcmd_reads(lead_a1::BoardEvent event,
                          std::uint32_t base,
                          const std::optional<ClockedPsc> &psc,
                          std::size_t first_access) {
    if (!psc) { return; }
    const auto &accesses = psc->registers.events;
    for (std::size_t index = first_access; index < accesses.size(); ++index) {
      const auto &access = accesses[index];
      if (!access.write && access.offset == ptcmd_offset) {
        record(event, UploadEventKind::ptcmd_read, base + ptcmd_offset, access.value);
      }
    }
  }

  void advance_arm(lead_a1::BoardEvent event) {
    const auto count = fixture.gpio.events.size();
    const auto syscfg_count = fixture.syscfg ? fixture.syscfg->events.size() : 0;
    const auto psc0_count = fixture.psc0 ? fixture.psc0->registers.events.size() : 0;
    const auto psc1_count = fixture.psc1 ? fixture.psc1->registers.events.size() : 0;
    if (fixture.aintc) {
      const auto lines = fixture.aintc->outputs();
      arm.set_interrupts({.irq = lines[1], .fiq = lines[0]});
    }
    const bool entering_arm0 =
        reset_reference && !entered_arm0 && arm.state().registers[15] == arm0_entry;
    if (entering_arm0) {
      check_loaded_section(fixture.memory, arm0_entry, reset_reference->local);
      check_loaded_section(fixture.memory, shared_base, reset_reference->shared);
      check_loaded_section(fixture.memory, code, fixture.reference_image);
    }
    const auto step = arm.step();
    if (step.exception) {
      if (*step.exception != lead_a1::ArmException::irq &&
          *step.exception != lead_a1::ArmException::fiq) {
        throw std::runtime_error("Unexpected MCU exception: " + step.assembly);
      }
      record(event, UploadEventKind::arm_interrupt, step.before, step.after);
    }
    if (reset_reference && event.timestamp == 0) {
      require(step.before == reset_vector);
      record(event, UploadEventKind::arm_reset, step.before, step.after);
    }
    record_bootcfg_reads(event, syscfg_count);
    record_ptcmd_reads(event, psc0_base, fixture.psc0, psc0_count);
    record_ptcmd_reads(event, psc1_base, fixture.psc1, psc1_count);
    if (entering_arm0) {
      record(event, UploadEventKind::arm0_entry, step.before, step.after);
      entered_arm0 = true;
    }
    for (std::size_t index = count; index < fixture.gpio.events.size(); ++index) {
      const auto &access = fixture.gpio.events[index];
      if (!access.write && access.offset == uploader_poll_input) {
        require(access.width == 2);
        record(event, UploadEventKind::poll, step.before, access.value);
      }
    }
  }

  void guest(lead_a1::BoardEvent event) {
    if (event.source == mcu_source) {
      advance_arm(event);
    } else if (released.at(event.source)) {
      advance_kernel(event, event.source == 0 ? first : second);
    }
  }

  void publish_dsp_release(lead_a1::BoardEvent event) {
    if (released.at(event.source)) { return; }
    if (!fixture.shared_bus) { throw std::logic_error("Missing SPI bus for DSP reset release"); }
    auto &kernel = event.source == 0 ? first : second;
    fixture.shared_bus->release_receiver(kernel.spi);
    released[event.source] = true;
    record(event, UploadEventKind::dsp_reset_release, kernel.cpu.state().pc, 0);
  }

  void publish_mcu(lead_a1::BoardEvent event) {
    const std::array before{first.spi.state().serial.selected, second.spi.state().serial.selected};
    fixture.progress();
    const std::array after{first.spi.state().serial.selected, second.spi.state().serial.selected};
    constexpr unsigned int first_select_pin = 11;
    for (unsigned int dsp = 0; dsp < after.size(); ++dsp) {
      if (before[dsp] != after[dsp]) {
        record(event, UploadEventKind::chip_select, first_select_pin + dsp, after[dsp] ? 1U : 0U);
      }
    }
  }

  void publish(lead_a1::BoardEvent event) {
    const auto sent = fixture.transmitted.size();
    const auto flash_words = fixture.flash_transfers.size();
    if (event.source == mcu_source) {
      publish_mcu(event);
    } else {
      publish_dsp_release(event);
    }
    for (std::size_t i = sent; i < fixture.transmitted.size(); ++i) {
      record(event, UploadEventKind::serial, static_cast<std::uint32_t>(i), fixture.transmitted[i]);
    }
    for (std::size_t i = flash_words; i < fixture.flash_transfers.size(); ++i) {
      const auto &[controller, data] = fixture.flash_transfers[i];
      record(event, UploadEventKind::flash_word, controller, data);
    }
    const auto before = fixture.gpio.device.state().banks[3].input;
    links.sample();
    const auto after = fixture.gpio.device.state().banks[3].input;
    if ((before.value & first_ready_pin) == 0 &&
        (after.known & after.value & first_ready_pin) != 0) {
      record(event, UploadEventKind::ready, second.cpu.state().pc, first_ready_pin);
    }
  }

  void report(lead_a1::BoardEvent event, const std::exception &error) const {
    std::cerr << "Paired uploader frontier=" << event.timestamp << " source=" << event.source
              << " ARM=";
    if (const auto pc = arm.state().registers[15]) {
      std::cerr << std::hex << *pc;
    } else {
      std::cerr << "unknown";
    }
    std::cerr << " DSP0=" << std::hex << first.cpu.state().pc << " DSP1=" << second.cpu.state().pc
              << std::dec << " retired=" << first.instructions << ',' << second.instructions
              << " DMA=" << first.dma_words << ',' << second.dma_words
              << " halfwords=" << fixture.transmitted.size();
    const auto interrupt =
        std::ranges::find_if(trace.rbegin(), trace.rend(), [](const UploadEvent &item) {
          return item.kind == UploadEventKind::arm_interrupt;
        });
    if (interrupt != trace.rend()) {
      std::cerr << " last-arm-interrupt=" << interrupt->clock << ':' << std::hex
                << interrupt->address << "->" << interrupt->value << std::dec;
    }
    std::cerr << ": " << error.what() << '\n';
  }

  void dispatch() {
    const auto claimed = scheduler.claim();
    if (!claimed) { throw std::logic_error("Missing paired uploader event"); }
    const auto event = claimed->event;
    if (!claimed->retired) {
      try {
        guest(event);
      } catch (const std::exception &error) {
        report(event, error);
        throw;
      }
      scheduler.retire(event);
    }
    try {
      publish(event);
    } catch (const std::exception &error) {
      report(event, error);
      throw;
    }
    scheduler.complete(event, event.timestamp + 1);
  }

  [[nodiscard]] bool reached_first_block(unsigned int part) const {
    return second.dma_words >= boot_dma_words + header_words + first_payload_words[part] &&
           second.cpu.state().pc == first_record_exit;
  }

  void run(bool first_block, unsigned int part) {
    constexpr unsigned int event_limit = 10000000;
    unsigned int events{};
    while ((reset_reference || arm.state().registers[15] != sentinel) && events < event_limit &&
           (!first_block || !reached_first_block(part))) {
      dispatch();
      ++events;
    }
    require(events < event_limit);
    if (first_block) {
      require(reached_first_block(part));
    } else {
      require(arm.state().registers[15] == sentinel);
      std::cout << "Paired original uploader returned after " << events << " actual events\n";
    }
  }
};

std::uint32_t record_dma_address(std::uint32_t index) {
  constexpr std::uint32_t boot_dma_start = 0x92000;
  if (index < boot_dma_words) { return boot_dma_start + index; }
  if (index < boot_dma_words + header_words) {
    return first_block_address + index - boot_dma_words;
  }
  return first_block_address;
}

void check_record_payload(const PairedUploaderRun &run, unsigned int part) {
  constexpr std::uint32_t destination = 0x1c0300;
  constexpr std::uint32_t tag_code = 3;
  const auto cells = first_payload_words[part] * 2;
  const auto header = boot_source[part] + (boot_dma_words * 4);
  const auto payload = header + (header_words * 4);
  require(reference_word(run.fixture, header, 4) == tag_code);
  require(reference_word(run.fixture, header + 4, 4) == cells);
  require(reference_word(run.fixture, header + 8, 4) == destination);
  const auto &state = run.second.cpu.state();
  require(state.pc == first_record_exit && state.depth == 0 && !state.count_loop);
  require(state.dag[0][0][0].value == destination + cells);
  for (std::uint32_t cell = 0; cell < cells; ++cell) {
    require(run.second.memory.read(
                {.address = destination + cell, .width = lead_a1::SharcWidth::short16}) ==
            reference_word(run.fixture, payload + (cell * 2), 2));
  }
  for (const auto guard : {destination - 1, destination + cells}) {
    require(run.second.memory.read({.address = guard, .width = lead_a1::SharcWidth::short16}) == 0);
  }
}

void check_dsp_boot_start(const PairedUploaderRun &run) {
  std::array<bool, 2> releases{};
  std::array<bool, 2> idle{};
  const auto times = run.dsp_release.value_or(DspReleaseTicks{});
  for (const auto &event : run.trace) {
    if (event.kind == UploadEventKind::dsp_reset_release) {
      require(run.dsp_release && event.source < releases.size());
      require(!releases[event.source] && !idle[event.source] &&
              event.clock == times[event.source] && event.address == dsp_boot_idle &&
              event.value == 0);
      releases[event.source] = true;
    } else if (event.kind == UploadEventKind::boot_idle) {
      require(event.source < idle.size());
      require(releases[event.source] == run.dsp_release.has_value() && !idle[event.source]);
      require(event.clock == (run.dsp_release ? times[event.source] + 1 : 0) &&
              event.address == dsp_boot_idle && event.value == dsp_boot_start);
      idle[event.source] = true;
    }
  }
  require(idle[0] && idle[1]);
  require(run.first.clocks + times[0] == run.second.clocks + times[1]);
}

void check_first_block(const PairedUploaderRun &run, unsigned int part) {
  constexpr std::array<std::uint32_t, 2> poll{0xc0134948, 0xc000525c};
  constexpr std::uint32_t boot_vector = 0x8c030;
  constexpr std::uint32_t boot_frame = 0x0208c005;
  constexpr unsigned int receiver = 1;
  constexpr std::size_t boot_halfwords = std::size_t{boot_dma_words} * 2;
  std::size_t sent{};
  std::size_t written{};
  bool receiver_idle{};
  bool boot_irq{};
  bool boot_returned{};
  bool ready{};
  bool saw_low{};
  bool saw_high{};
  bool reset_retired{};
  bool arm0_entered{};
  std::array<bool, 2> selected{};
  const UploadEvent *last_grant = nullptr;
  for (const auto &event : run.trace) {
    switch (event.kind) {
      case UploadEventKind::dsp_reset_release: break;
      case UploadEventKind::boot_idle:
        receiver_idle = receiver_idle || event.source == receiver;
        break;
      case UploadEventKind::arm_reset:
        require(run.reset_reference && !reset_retired && event.clock == 0 &&
                event.source == mcu_source && event.address == reset_vector);
        reset_retired = true;
        break;
      case UploadEventKind::arm_interrupt: require(event.source == mcu_source); break;
      case UploadEventKind::arm0_entry:
        require(reset_retired && !arm0_entered && event.source == mcu_source &&
                event.address == arm0_entry);
        arm0_entered = true;
        break;
      case UploadEventKind::bootcfg_read:
        require(reset_retired);
        require(event.source == mcu_source);
        require(event.address == bootcfg_address);
        break;
      case UploadEventKind::ptcmd_read:
        require(!run.reset_reference || reset_retired);
        require(event.source == mcu_source);
        require(event.address == psc0_base + ptcmd_offset ||
                event.address == psc1_base + ptcmd_offset);
        break;
      case UploadEventKind::flash_word:
        require(reset_retired);
        require(event.source == mcu_source);
        break;
      case UploadEventKind::chip_select: {
        constexpr unsigned int first_pin = 11;
        require(event.address >= first_pin);
        const auto dsp = event.address - first_pin;
        require(event.source == mcu_source && dsp < selected.size() && event.value <= 1);
        require(selected[dsp] != (event.value != 0));
        selected[dsp] = event.value != 0;
        break;
      }
      case UploadEventKind::serial:
        require(
            receiver_idle && (!run.reset_reference || arm0_entered) && event.source == mcu_source &&
            selected[receiver] && !selected[0] && event.address == sent &&
            event.value == reference_word(run.fixture, boot_source[part] + (event.address * 2), 2));
        require(sent < boot_halfwords || saw_high);
        ++sent;
        break;
      case UploadEventKind::dma: {
        const bool boot = written < boot_dma_words;
        const auto index = static_cast<std::uint32_t>(written);
        require(event.source == receiver && event.address == record_dma_address(index) &&
                event.value == reference_word(run.fixture, boot_source[part] + (index * 4), 4));
        require(boot || saw_high);
        ++written;
        last_grant = &event;
        break;
      }
      case UploadEventKind::dma_hold:
        require(saw_high && event.source == receiver);
        require(last_grant != nullptr && event.clock == last_grant->clock &&
                event.value == last_grant->address);
        break;
      case UploadEventKind::boot_irq:
        require(!boot_irq && written == boot_dma_words && event.source == receiver &&
                event.address == boot_vector && event.value == boot_frame);
        boot_irq = true;
        break;
      case UploadEventKind::boot_return:
        require(boot_irq && !boot_returned && event.source == receiver &&
                event.address == dsp_boot_start);
        boot_returned = true;
        break;
      case UploadEventKind::ready:
        require(boot_returned && saw_low && !ready && event.source == receiver);
        ready = true;
        break;
      case UploadEventKind::poll: {
        require(event.source == mcu_source && event.address == poll[part] && !saw_high);
        saw_high = (event.value & first_ready_pin) != 0;
        require(!saw_high || ready);
        saw_low = saw_low || !saw_high;
        break;
      }
      default: throw std::logic_error("Unknown original uploader trace event");
    }
  }
  const auto total = std::size_t{boot_dma_words} + header_words + first_payload_words[part];
  require(saw_high && written == total && sent >= total * 2);
  require(arm0_entered == run.reset_reference.has_value());
  const auto &received = run.second.spi.state();
  require(received.serial.remaining == 0 && !received.overflow);
  require(run.first.dma_words == 0 && run.first.instructions == 0 &&
          run.first.cpu.state().spi_boot == lead_a1::SharcSpiBootPhase::idle);
  require(run.second.ram_holds > 0);
  check_dsp_boot_start(run);
  check_record_payload(run, part);
}

struct Psc0Handoff {
  lead_a1::PscModuleStates modules;
  std::optional<std::uint32_t> idle_ptcmd;
};

constexpr std::uint32_t pruss_intc_base = 0x01c34000;
constexpr std::size_t pruss_intc_bytes = 0x3000;

struct Arm0Image {
  ArmSections sections;
  std::span<const std::byte> handoff;
  bool ignore_first_level_bit4{};
  bool high_vectors{};
  std::optional<Psc0Handoff> psc0;
  std::optional<TimerClock> timer_clock;
  std::optional<PanelInputs> panel_inputs;
};

constexpr std::array<std::uint32_t, 2> uploader_entries{0xc01348b8, 0xc00051cc};

void map_early_arm_devices(Fixture &fixture) {
  constexpr std::uint32_t pll_base = 0x01c11000;
  constexpr std::uint32_t aintc_base = 0xfffee000;
  fixture.aintc.emplace(lead_a1::Aintc::reset_reference());
  fixture.memory.map_device(
      {.address = aintc_base, .size = 0x2000, .name = "AINTC", .executable = false},
      *fixture.aintc);
  fixture.pll_reset.latch(lead_a1::PllResetCause::power_on);
  fixture.memory.map_device(
      {.address = pll_base, .size = 0x1000, .name = "PLLC", .executable = false},
      fixture.pll_reset);
}

void map_timers(Fixture &fixture, const std::optional<TimerClock> &clock) {
  if (!clock) { return; }
  if (clock->period == 0 || clock->first_edge == 0) {
    throw std::invalid_argument("Timer AUXCLK period and first edge must be positive");
  }
  fixture.timers.emplace(*clock, fixture.ticks);
  for (std::size_t i = 0; i < timer_bases.size(); ++i) {
    fixture.memory.map_device(
        {.address = timer_bases[i], .size = 0x1000, .name = "Timer64P", .executable = false},
        fixture.timers->registers[i]);
  }
}

void map_panel(Fixture &fixture, const std::optional<PanelInputs> &inputs) {
  if (!inputs) { return; }
  constexpr std::uint32_t cs2_base = 0x60000000;
  constexpr unsigned int startup_selector = 1;
  constexpr unsigned int gpio_bank = 4;
  fixture.panel.emplace(fixture.ticks);
  fixture.panel->device.sample(startup_selector, inputs->select_one);
  fixture.memory.map_device(
      {.address = cs2_base, .size = 8, .name = "EMIFA CS2 panel", .executable = false},
      *fixture.panel);
  if (inputs->gpio_bank4) {
    fixture.gpio.device.sample(gpio_bank, {.value = *inputs->gpio_bank4, .known = all_gpio_bits});
  }
}

void map_early_arm_ram(Fixture &fixture,
                       std::span<const std::byte> external,
                       ArmSections sections,
                       std::size_t local_offset) {
  constexpr std::size_t external_bytes = std::size_t{16} * 1024 * 1024;
  constexpr std::size_t local_bytes = std::size_t{8} * 1024;
  fixture.memory.map({.address = code, .size = external_bytes, .name = "reference external RAM"},
                     external);
  fixture.memory.map({.address = shared_base, .size = shared_bytes, .name = "reference shared RAM"},
                     sections.shared);
  fixture.memory.map(
      {.address = reset_vector, .size = local_bytes, .name = "reference ARM local RAM"},
      sections.local,
      local_offset);
}

void map_psc0(Fixture &fixture, const Psc0Handoff &initial) {
  fixture.psc0.emplace(
      lead_a1::PscInstance::psc0, fixture.ticks, initial.idle_ptcmd, initial.modules);
  fixture.pruss_intc.emplace(initial.modules.pru, fixture.ticks);
  fixture.clock_psc0();
  fixture.memory.map_device(
      {.address = psc0_base, .size = 0x1000, .name = "PSC0", .executable = false},
      fixture.psc0->registers);
  fixture.memory.map_device({.address = pruss_intc_base,
                             .size = pruss_intc_bytes,
                             .name = "PRUSS INTC",
                             .executable = false},
                            *fixture.pruss_intc);
}

void map_arm0(Fixture &fixture, Arm0Image image) {
  constexpr auto handoff_offset = handoff_line - shared_base;
  if (!image.handoff.empty() &&
      (image.handoff.size() != handoff_bytes || image.sections.shared.size() > handoff_offset)) {
    throw std::invalid_argument("ARM0 handoff must cover exactly 32 bytes at 0x8001ffe0");
  }
  map_early_arm_devices(fixture);
  map_timers(fixture, image.timer_clock);
  map_panel(fixture, image.panel_inputs);
  if (image.psc0) { map_psc0(fixture, *image.psc0); }
  map_early_arm_ram(fixture, fixture.reference_image, image.sections, arm0_entry - reset_vector);
  for (std::size_t i = 0; i < image.handoff.size(); ++i) {
    fixture.memory.write({.address = handoff_line + static_cast<std::uint32_t>(i)},
                         std::to_integer<std::uint8_t>(image.handoff[i]));
  }
}

void map_spi_psc(Fixture &fixture, PscSamples readbacks) {
  map_psc0(fixture, {.modules = {}, .idle_ptcmd = readbacks[0]});
  fixture.psc1.emplace(lead_a1::PscInstance::psc1, fixture.ticks, readbacks[1]);
  fixture.psc1->clock(fixture.ticks, fixture.spi1.device);
  fixture.memory.map_device(
      {.address = psc1_base, .size = 0x1000, .name = "PSC1", .executable = false},
      fixture.psc1->registers);
}

void map_reset(Fixture &fixture, ResetImages images) {
  if (images.vectors.size() != arm0_entry - reset_vector || images.rom.size() != rom_bytes) {
    throw std::invalid_argument("MCU reset needs the 32-byte high vector area and 64 KiB ROM");
  }
  map_early_arm_devices(fixture);
  map_timers(fixture, images.timer_clock);
  map_panel(fixture, images.panel_inputs);
  map_spi_psc(fixture, images.idle_ptcmd);
  fixture.syscfg.emplace(images.boot_pins, fixture.ticks);
  fixture.memory.map_device(
      {.address = syscfg_base, .size = 0x1000, .name = "SYSCFG", .executable = false},
      *fixture.syscfg);
  map_early_arm_ram(fixture, {}, {.shared = {}, .local = images.vectors}, 0);
  fixture.memory.map(
      {.address = rom_base, .size = rom_bytes, .name = "reference ARM ROM", .writable = false},
      images.rom);
  if (!images.flash.empty()) { fixture.connect_flash(images.flash, images.flash_controller); }
}

constexpr std::size_t arm_cache_bytes = std::size_t{16} * 1024;
constexpr std::uint32_t masked_supervisor = 0xd3;
constexpr std::uint32_t high_vector_bit = 0x2000;

lead_a1::ArmSystemInitial arm0_system(const Arm0Image &image) {
  auto system = profile();
  if (image.high_vectors) { system.control = base_control | high_vector_bit; }
  system.instruction_cache_bytes = arm_cache_bytes;
  system.data_cache_bytes = arm_cache_bytes;
  // Explicit candidate loader inputs, including one I-cache way and empty TLB.
  constexpr std::uint32_t only_way_zero = 0xfffe;
  constexpr std::uint32_t all_ways = 0xfff0;
  system.instruction_lockdown = only_way_zero;
  system.data_lockdown = all_ways;
  system.mmu = lead_a1::ArmMmuInitial{.translation_table = {},
                                      .domain_access = {},
                                      .fcse_pid = 0,
                                      .context_id = {},
                                      .tlb_lockdown = 0,
                                      .tlb_invalid = true,
                                      .locked_tlb_invalid = true,
                                      .ignore_first_level_bit4 = image.ignore_first_level_bit4};
  return system;
}

lead_a1::ArmSystemInitial reset_system() {
  auto system = profile();
  system.control = base_control | high_vector_bit;
  system.instruction_cache_bytes = arm_cache_bytes;
  system.data_cache_bytes = arm_cache_bytes;
  system.mmu.emplace();
  system.mmu->fcse_pid = 0;
  return system;
}

lead_a1::ArmState reset_state() {
  lead_a1::ArmState initial;
  initial.cpsr = masked_supervisor;
  initial.registers[15] = reset_vector;
  return initial;
}

lead_a1::ArmState initialize_paired_arm(Fixture &fixture,
                                        const std::filesystem::path &spec,
                                        unsigned int part,
                                        std::optional<Arm0Image> arm0) {
  lead_a1::ArmState initial;
  if (arm0) {
    map_arm0(fixture, *arm0);
    constexpr std::uint32_t saved_r3 = 0x33445566;
    constexpr std::uint32_t saved_r7 = 0x778899aa;
    constexpr std::uint32_t saved_r9 = 0x99aabbcc;
    constexpr std::uint32_t saved_r10 = 0xaabbccdd;
    constexpr std::uint32_t saved_r11 = 0xbbccddee;
    initial.cpsr = masked_supervisor;
    initial.registers[3] = saved_r3;
    initial.registers[7] = saved_r7;
    initial.registers[9] = saved_r9;
    initial.registers[10] = saved_r10;
    initial.registers[11] = saved_r11;
    initial.registers[15] = arm0_entry;
    return initial;
  }
  fixture.map_uploader_memory(placements[part]);
  const auto endpoint = factory(fixture, spec, placements[part], false);
  initial.cpsr = uploader_status;
  constexpr std::uint32_t marker = 0x11223300;
  for (unsigned int reg = 0; reg < 13; ++reg) { initial.registers[reg] = marker + reg; }
  initial.registers[0] = endpoint;
  initial.registers[13] = stack;
  initial.registers[14] = sentinel;
  initial.registers[15] = uploader_entries[part];
  return initial;
}

template <typename Check>
std::vector<UploadEvent> with_paired_board(Fixture &fixture,
                                           lead_a1::Arm &arm,
                                           bool early_start,
                                           std::optional<ArmSections> reset_reference,
                                           Check check,
                                           std::optional<DspReleaseTicks> dsp_release = {}) {
  fixture.runtime.emplace(lead_a1::SharcSpiSlaveBootReference{}, fixture.dsp_steps);
  fixture.dsp_channel = 1;
  fixture.external_serial_dma = true;
  auto wiring = lead_a1::SpiSharcWiring{
      .bank = 2, .select_pin = 12, .clock_pin = 9, .mosi_pin = 10, .active_low = true};
  if (early_start) {
    wiring.clock_pull = true;
    wiring.select_pull = true;
  }
  fixture.serial_link.emplace(fixture.spi0.device, fixture.gpio.device, fixture.dsp_memory, wiring);
  fixture.connect_peer(dsp_release.has_value());
  if (!fixture.other_receiver) { throw std::logic_error("Missing actual paired boot receiver"); }
  // Explicit LOW latch/pull reference inputs, not measured Nord reset values.
  PairedKernel first(fixture.other_memory, *fixture.other_receiver, false);
  PairedKernel second(fixture.dsp_memory, fixture.runtime->device, false);
  const std::array participants{&first.cpu, &second.cpu};
  lead_a1::ProcessorLinks links(fixture.gpio.device,
                                participants,
                                {{.bank = 3, .pin = 0, .dsp = 0, .flag = 0},
                                 {.bank = 3, .pin = 1, .dsp = 0, .flag = 1, .pull = false},
                                 {.bank = 3, .pin = 2, .dsp = 1, .flag = 0},
                                 {.bank = 3, .pin = 3, .dsp = 1, .flag = 1, .pull = false}});
  constexpr std::uint16_t unconnected = 0xfff0;
  fixture.gpio.device.sample(3, {.known = unconnected});
  links.sample();
  fixture.transmitted.clear();
  PairedUploaderRun run{.fixture = fixture,
                        .arm = arm,
                        .first = first,
                        .second = second,
                        .links = links,
                        .dsp_release = dsp_release,
                        .trace = {},
                        .reset_reference = reset_reference};
  check(run);
  return std::move(run.trace);
}

std::vector<UploadEvent> original_paired_uploader(std::span<const std::byte> image,
                                                  const std::filesystem::path &spec,
                                                  unsigned int part,
                                                  bool first_block,
                                                  std::optional<Arm0Image> arm0 = {}) {
  Fixture fixture(image);
  const auto initial = initialize_paired_arm(fixture, spec, part, arm0);
  const auto system = arm0 ? arm0_system(*arm0) : profile();
  lead_a1::Arm arm(fixture.memory, spec, initial, system);
  constexpr DspReleaseTicks test_releases{5, 2};
  const auto releases = first_block && !arm0 ? std::optional{test_releases} : std::nullopt;
  return with_paired_board(
      fixture,
      arm,
      arm0.has_value(),
      {},
      [&](PairedUploaderRun &run) {
        run.run(first_block, part);
        if (first_block) { check_first_block(run, part); }
      },
      releases);
}

std::vector<UploadEvent> original_paired_reset(std::span<const std::byte> image,
                                               const std::filesystem::path &spec,
                                               unsigned int part,
                                               ArmSections sections,
                                               ResetImages inputs) {
  Fixture fixture(image);
  map_reset(fixture, inputs);
  lead_a1::Arm arm(fixture.memory, spec, reset_state(), reset_system());
  return with_paired_board(
      fixture,
      arm,
      true,
      sections,
      [&](PairedUploaderRun &run) {
        run.run(true, part);
        check_first_block(run, part);
      },
      inputs.dsp_release);
}

void put_fixture_word(std::span<std::byte> output, std::uint32_t word) {
  constexpr std::uint32_t byte_mask = 0xff;
  for (unsigned int i = 0; i < sizeof(word); ++i) {
    output[i] = static_cast<std::byte>((word >> (i * 8)) & byte_mask);
  }
}

void check_arm0_handoff_mapping() {
  constexpr std::array prefix{std::byte{0xa3}};
  std::array<std::byte, handoff_bytes> handoff{};
  for (std::size_t i = 0; i < handoff.size(); ++i) { handoff[i] = static_cast<std::byte>(i); }
  Fixture fixture({});
  map_arm0(fixture,
           {.sections = {.shared = prefix, .local = {}},
            .handoff = handoff,
            .psc0 = std::nullopt,
            .timer_clock = std::nullopt,
            .panel_inputs = std::nullopt});
  require(fixture.memory.peek(shared_base) == prefix.front());
  require(!fixture.memory.peek(shared_base + 1) && !fixture.memory.peek(handoff_line - 1));
  for (std::size_t i = 0; i < handoff.size(); ++i) {
    require(fixture.memory.peek(handoff_line + static_cast<std::uint32_t>(i)) == handoff[i]);
  }
  constexpr std::uint32_t mailbox_halfword = 0x8001fff6;
  constexpr unsigned int expected_mailbox = 0x1716;
  require(fixture.memory.read({.address = mailbox_halfword, .size = 2}) == expected_mailbox);
}

void check_paired_reset(const std::filesystem::path &spec) {
  constexpr std::uint32_t local_word = 0xe3a0202a; // MOV r2, #42
  constexpr unsigned int expected_r2 = 42;
  constexpr std::uint32_t shared_word = 0xa55aa55a;
  constexpr std::uint32_t code_word = 0x11223344;
  // ADR and LDM load three address/value pairs. STR installs each word before BX to ARM0.
  constexpr std::array loader{0xe28f6010U,
                              0xe896003fU,
                              0xe5801000U,
                              0xe5823000U,
                              0xe5845000U,
                              0xe12fff10U,
                              arm0_entry,
                              local_word,
                              shared_base,
                              shared_word,
                              code,
                              code_word};
  std::array<std::byte, arm0_entry - reset_vector> vectors{};
  constexpr std::uint32_t vector_branch = 0xeaff7ffe; // B from the high vector to the ROM base.
  put_fixture_word(vectors, vector_branch);
  std::vector<std::byte> rom(rom_bytes);
  for (std::size_t i = 0; i < loader.size(); ++i) {
    put_fixture_word(std::span(rom).subspan(i * sizeof(loader[0])), loader[i]);
  }
  std::array<std::byte, 4> local{};
  std::array<std::byte, 4> shared{};
  std::array<std::byte, 4> expected_code{};
  put_fixture_word(local, local_word);
  put_fixture_word(shared, shared_word);
  put_fixture_word(expected_code, code_word);
  const auto run = [&] {
    Fixture fixture(expected_code);
    map_reset(fixture,
              {.vectors = vectors,
               .rom = rom,
               .flash = {},
               .boot_pins = {},
               .timer_clock = std::nullopt,
               .panel_inputs = std::nullopt});
    require(!fixture.memory.peek(arm0_entry) && !fixture.memory.peek(shared_base) &&
            !fixture.memory.peek(handoff_line) && !fixture.memory.peek(code));
    lead_a1::Arm arm(fixture.memory, spec, reset_state(), reset_system());
    return with_paired_board(
        fixture,
        arm,
        true,
        ArmSections{.shared = shared, .local = local},
        [&](PairedUploaderRun &board) {
          constexpr unsigned int events = 17;
          for (unsigned int i = 0; i < events; ++i) { board.dispatch(); }
          require(board.entered_arm0 && arm.state().registers[2] == expected_r2 &&
                  board.first.clocks == 2 && board.second.clocks == 5);
          check_dsp_boot_start(board);
        },
        DspReleaseTicks{5, 2});
  };
  const std::vector<UploadEvent> expected{{.clock = 0,
                                           .source = 2,
                                           .kind = UploadEventKind::arm_reset,
                                           .address = 0xffff0000,
                                           .value = 0xfffd0000},
                                          {.clock = 2,
                                           .source = 1,
                                           .kind = UploadEventKind::dsp_reset_release,
                                           .address = 0x8c004,
                                           .value = 0},
                                          {.clock = 3,
                                           .source = 1,
                                           .kind = UploadEventKind::boot_idle,
                                           .address = 0x8c004,
                                           .value = 0x8c005},
                                          {.clock = 5,
                                           .source = 0,
                                           .kind = UploadEventKind::dsp_reset_release,
                                           .address = 0x8c004,
                                           .value = 0},
                                          {.clock = 6,
                                           .source = 0,
                                           .kind = UploadEventKind::boot_idle,
                                           .address = 0x8c004,
                                           .value = 0x8c005},
                                          {.clock = 7,
                                           .source = 2,
                                           .kind = UploadEventKind::arm0_entry,
                                           .address = 0xffff0020,
                                           .value = 0xffff0024}};
  require(run() == expected && run() == expected);
  expected_code[0] = std::byte{0};
  try {
    static_cast<void>(run());
  } catch (const std::runtime_error &error) {
    require(std::string_view(error.what()) ==
            "ARM0 handoff differs at 0xc0000000 before execution at PC 0xffff0020");
    check_arm0_handoff_mapping();
    return;
  }
  throw std::logic_error("Accepted a mismatched CODE section at ARM0 entry");
}

struct FlashBootSample {
  std::uint16_t pins;
  std::uint32_t controller_address;
  std::uint32_t ptcmd_address;
  std::uint32_t idle_ptcmd;
};

void check_spi_psc(const Fixture &fixture, unsigned int controller) {
  const auto &psc = controller == 0 ? fixture.psc0 : fixture.psc1;
  if (!psc) { throw std::logic_error("Missing boot PSC"); }
  constexpr std::uint32_t ptstat = 0x128;
  constexpr std::uint32_t spi0_mdstat = 0x810;
  constexpr std::uint32_t spi1_mdstat = 0x828;
  constexpr std::uint64_t state_mask = 0x3f;
  const auto status = controller == 0 ? spi0_mdstat : spi1_mdstat;
  bool busy{};
  bool saw_enabled{};
  for (const auto &event : psc->registers.events) {
    if (event.write) { continue; }
    if (event.offset == ptstat && event.value == 1) { busy = true; }
    if (event.offset == status && (event.value & state_mask) == 3) { saw_enabled = true; }
  }
  require(busy && saw_enabled && !psc->registers.device.transitioning() &&
          psc->registers.device.spi_state() == lead_a1::ModuleState::enabled);
}

void original_spi_power(std::span<const std::byte> image,
                        const std::filesystem::path &spec,
                        unsigned int part) {
  constexpr std::array<std::uint32_t, 2> entries{0xc018cd9c, 0xc0042ef0};
  constexpr std::array<std::uint32_t, 2> modules{4, 10};
  constexpr std::array<std::uint32_t, 2> controls{0xa10, 0xa28};
  constexpr std::uint32_t pd0 = 0;
  constexpr std::uint32_t spi_enabled = 3;
  for (unsigned int controller = 0; controller < modules.size(); ++controller) {
    Fixture fixture(image, placements[part]);
    map_spi_psc(fixture, {0, 0});
    fixture.memory.write({.address = stack, .size = 4}, spi_enabled);
    const auto result =
        call(fixture, spec, entries[part], {0, controller, modules[controller], pd0});
    require(result.registers[0] == 0);
    check_spi_psc(fixture, controller);
    if (!fixture.psc0 || !fixture.psc1) { throw std::logic_error("Missing SPI PSCs"); }
    const auto &psc0 = *fixture.psc0;
    const auto &psc1 = *fixture.psc1;
    const auto &active = controller == 0 ? psc0 : psc1;
    const auto &idle = controller == 0 ? psc1 : psc0;
    require(idle.registers.events.empty() &&
            idle.registers.device.spi_state() == lead_a1::ModuleState::reset_disabled);
    std::vector<Event> commands;
    for (const auto &event : active.registers.events) {
      if (event.write || event.offset == ptcmd_offset) { commands.push_back(event); }
    }
    require(commands.size() == 3);
    require(commands[0].write && commands[0].offset == controls[controller] &&
            commands[0].width == 4 && commands[0].value == spi_enabled);
    require(!commands[1].write && commands[1].offset == ptcmd_offset && commands[1].width == 4 &&
            commands[1].value == 0);
    require(commands[2].write && commands[2].offset == ptcmd_offset && commands[2].width == 4 &&
            commands[2].value == 1);
  }
}

struct PruTransition {
  std::uint32_t original_entry;
  std::uint64_t before;
  std::uint64_t after;
  lead_a1::ModuleState requested;
};

void check_pru_transition(Fixture &fixture,
                          const std::filesystem::path &spec,
                          PruTransition transition) {
  constexpr std::uint32_t ptstat = 0x128;
  constexpr std::uint32_t pru_mdstat = 0x834;
  constexpr std::uint32_t pru_mdctl = 0xa34;
  constexpr std::uint64_t state_mask = 0x3f;
  if (!fixture.psc0) { throw std::logic_error("Missing original PRU PSC"); }
  const auto &psc = *fixture.psc0;
  const auto checkpoint = psc.registers.events.size();
  static_cast<void>(call(fixture, spec, transition.original_entry, {object, 0, 0, 0}));
  const auto next_state = static_cast<std::uint64_t>(transition.requested);
  const std::array expected{
      Event{.offset = ptstat, .width = 4, .value = 0},
      Event{.offset = pru_mdstat, .width = 4, .value = transition.before},
      Event{.offset = pru_mdctl, .width = 4, .value = transition.before & state_mask},
      Event{.offset = pru_mdctl, .width = 4, .value = next_state, .write = true},
      Event{.offset = ptcmd_offset, .width = 4, .value = 0},
      Event{.offset = ptcmd_offset, .width = 4, .value = 1, .write = true},
      Event{.offset = ptstat, .width = 4, .value = 1},
      Event{.offset = ptstat, .width = 4, .value = 0},
      Event{.offset = pru_mdstat, .width = 4, .value = transition.after}};
  const auto actual = std::span(psc.registers.events).subspan(checkpoint);
  require(std::ranges::equal(actual, expected, [](const Event &first, const Event &second) {
    return first.offset == second.offset && first.width == second.width &&
           first.value == second.value && first.write == second.write;
  }));
  require(psc.registers.device.pru_state() == transition.requested &&
          psc.registers.device.spi_state() == lead_a1::ModuleState::reset_disabled);
}

void check_pruss_constructor(Fixture &fixture,
                             const std::filesystem::path &spec,
                             unsigned int part) {
  constexpr std::array<std::uint32_t, 2> entries{0xc01908dc, 0xc0046c90};
  constexpr std::uint32_t ger = 0x10;
  constexpr std::uint32_t hmr = 0x800;
  constexpr unsigned int host_writes = 12;
  constexpr std::uint32_t sipr = 0xd00;
  constexpr std::uint32_t sitr = 0xd80;
  constexpr std::uint32_t polarity = 0xffffffff;
  constexpr std::uint32_t original_edges = 0x1c000000;
  if (!fixture.pruss_intc) { throw std::logic_error("Missing original PRUSS INTC"); }
  static_cast<void>(call(fixture, spec, entries[part], {object, 0, 0, 0}));
  const auto &events = fixture.pruss_intc->events;
  require(events.size() == 2 + host_writes + 4);
  require(events[0].offset == ger && events[0].width == 4 && events[0].value == 0 &&
          !events[0].write);
  require(events[1].offset == ger && events[1].width == 4 && events[1].value == 1 &&
          events[1].write);
  for (unsigned int lane = 0; lane < host_writes; ++lane) {
    const auto &event = events[lane + 2];
    require(event.offset == hmr + lane && event.width == 1 && event.value == lane && event.write);
  }
  constexpr std::array offsets{sipr, sipr + 4, sitr, sitr + 4};
  constexpr std::array values{polarity, polarity, original_edges, 0U};
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    const auto &event = events[2 + host_writes + i];
    require(event.offset == offsets[i] && event.width == 4 && event.value == values[i] &&
            event.write);
  }
  require(fixture.memory.read({.address = object, .size = 4}) == pruss_intc_base);
}

void original_pru_power(std::span<const std::byte> image,
                        const std::filesystem::path &spec,
                        unsigned int part) {
  constexpr std::array<std::uint32_t, 2> enable{0xc018cce4, 0xc0042e38};
  constexpr std::array<std::uint32_t, 2> sync_reset{0xc018cd40, 0xc0042e94};
  constexpr std::uint64_t reset_status = 0xb00;
  constexpr std::uint64_t enabled_status = 0x1f03;
  constexpr std::uint64_t sync_reset_status = 0x1b01;
  Fixture fixture(image, placements[part]);
  map_psc0(fixture, {.modules = {}, .idle_ptcmd = 0});
  fixture.memory.write({.address = object, .size = 4}, psc0_base);
  check_pru_transition(fixture,
                       spec,
                       {.original_entry = enable[part],
                        .before = reset_status,
                        .after = enabled_status,
                        .requested = lead_a1::ModuleState::enabled});
  check_pruss_constructor(fixture, spec, part);
  fixture.memory.write({.address = object, .size = 4}, psc0_base);
  check_pru_transition(fixture,
                       spec,
                       {.original_entry = sync_reset[part],
                        .before = enabled_status,
                        .after = sync_reset_status,
                        .requested = lead_a1::ModuleState::sync_reset});
}

void check_timer_constructor(Fixture &fixture,
                             const std::filesystem::path &spec,
                             unsigned int part,
                             unsigned int timer) {
  constexpr std::array entries{0xc018bd6cU, 0xc0041ec0U};
  constexpr std::array channels{1U, 3U};
  constexpr std::array frequencies{24000U, 1U};
  constexpr std::array periods{1000U, 24000000U};
  constexpr std::array irq_indices{22U, 24U};
  constexpr std::uint32_t tgcr = 0x24;
  constexpr std::uint32_t tim34 = 0x14;
  constexpr std::uint32_t prd34 = 0x1c;
  constexpr std::array offsets{
      tgcr, tgcr, tgcr, tgcr, tgcr, tgcr, tim34, tim34, tgcr, tgcr, tgcr, tgcr, prd34, prd34};
  const std::array values{0U, 4U, 4U, 4U, 4U, 6U, 0U, 0U, 6U, 6U, 6U, 6U, 0U, periods[timer]};
  static_cast<void>(
      call(fixture, spec, entries[part], {object, channels[timer], frequencies[timer], 0}));
  if (!fixture.timers) { throw std::logic_error("Missing original Timer64P"); }
  const auto &events = fixture.timers->registers[timer].events;
  require(events.size() == offsets.size());
  for (std::size_t i = 0; i < offsets.size(); ++i) {
    const auto &item = events[i];
    require(item.offset == offsets[i] && item.width == 4 && item.value == values[i] &&
            item.write == (i % 2 != 0));
  }
  require(fixture.memory.read({.address = object, .size = 4}) == timer_bases[timer]);
  require(fixture.memory.read({.address = object + 4, .size = 1}) == irq_indices[timer]);
  require(fixture.memory.read({.address = object + 5, .size = 1}) == 1);
}

void check_timer_irq(Fixture &fixture, lead_a1::Aintc &aintc, const std::filesystem::path &spec) {
  constexpr std::uint32_t global_enable = 0x10;
  constexpr std::uint32_t enable_index = 0x28;
  constexpr std::uint32_t host_enable = 0x34;
  constexpr std::uint32_t timer0_channel = 0x416;
  constexpr std::uint32_t source = 22;
  constexpr std::uint32_t unmasked_supervisor = 0x13;
  constexpr std::uint32_t irq_vector = 0x18;
  aintc.write({.address = global_enable, .size = 4}, 1);
  aintc.write({.address = enable_index, .size = 4}, source);
  aintc.write({.address = host_enable, .size = 4}, 1);
  aintc.write({.address = timer0_channel, .size = 1}, 2);
  lead_a1::ArmState initial;
  initial.cpsr = unmasked_supervisor;
  initial.registers[15] = code;
  lead_a1::Arm arm(fixture.memory, spec, initial, profile());
  const auto trace = with_paired_board(fixture, arm, true, {}, [&](PairedUploaderRun &board) {
    board.advance_arm({.timestamp = fixture.ticks, .source = mcu_source});
    require(arm.state().registers[15] == irq_vector);
  });
  require(trace.size() == 1 && trace.front().kind == UploadEventKind::arm_interrupt &&
          trace.front().address == code && trace.front().value == irq_vector);
}

void original_timers(std::span<const std::byte> image,
                     const std::filesystem::path &spec,
                     unsigned int part) {
  constexpr std::array start{0xc018c038U, 0xc004218cU};
  constexpr TimerClock clock{.period = 3, .first_edge = 2};
  constexpr std::uint32_t tim34 = 0x14;
  constexpr std::uint32_t first_period = 1000;
  constexpr std::uint32_t timer0_irq = 1U << 22;
  Fixture fixture(image, placements[part]);
  map_early_arm_devices(fixture);
  map_timers(fixture, clock);
  check_timer_constructor(fixture, spec, part, 1);
  check_timer_constructor(fixture, spec, part, 0);
  static_cast<void>(call(fixture, spec, start[part], {object, 1, 0, 0}));
  if (!fixture.timers || !fixture.aintc) { throw std::logic_error("Missing MCU timer hardware"); }
  auto &timers = *fixture.timers;
  auto &timer0 = timers.registers[0].device;
  auto &aintc = *fixture.aintc;
  const auto initial = timer0.read({.address = tim34, .size = 4});
  require(initial < first_period && aintc.state().pending[0] == 0);
  const auto last_edge = fixture.ticks - ((fixture.ticks - clock.first_edge) % clock.period);
  const auto match_tick = last_edge + ((first_period - initial) * clock.period);
  while (fixture.ticks + 1 < match_tick) { fixture.progress(); }
  require(aintc.state().pending[0] == 0);
  fixture.progress();
  require(aintc.state().pending[0] == timer0_irq &&
          timer0.read({.address = tim34, .size = 4}) == first_period);
  auto &timer1 = timers.registers[1].device;
  require(timer1.read({.address = tim34, .size = 4}) == 0);
  check_timer_irq(fixture, aintc, spec);
}

void original_panel_probe(std::span<const std::byte> image,
                          const std::filesystem::path &spec,
                          unsigned int part) {
  constexpr std::array entries{0xc00067f8U, 0xc0001ac8U};
  constexpr std::array<std::uint8_t, 2> samples{0x3f, 0x7f};
  constexpr std::uint64_t slots_between_accesses = 93;
  constexpr std::uint32_t selector = 7;
  Fixture fixture(image, placements[part]);
  map_panel(fixture, PanelInputs{.select_one = {}, .gpio_bank4 = {}});
  if (!fixture.panel) { throw std::logic_error("Missing panel scan port"); }
  auto &panel = *fixture.panel;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    panel.device.sample(1, samples[i]);
    panel.events.clear();
    const auto result = call(fixture, spec, entries[part], {object, 0, 0, 0});
    require(result.registers[0] == i && panel.events.size() == 2);
    const auto &write = panel.events.front();
    const auto &read = panel.events.back();
    require(write.offset == selector && write.width == 1 && write.value == 1 && write.write);
    require(read.offset == 0 && read.width == 1 && read.value == samples[i] && !read.write &&
            read.instruction - write.instruction == slots_between_accesses);
  }
}

void check_flash_trace(std::span<const UploadEvent> trace, FlashBootSample sample) {
  constexpr std::array words{
      0x0300ffffU, 0x0125ffffU, 0x2a20U, 0xa0e3U, 0x5aa5U, 0x5aa5U, 0x4433U, 0x2211U};
  require(trace.size() == words.size() + 6);
  require(trace[0].kind == UploadEventKind::boot_idle && trace[0].source == 0 &&
          trace[1].kind == UploadEventKind::boot_idle && trace[1].source == 1 &&
          trace[2].kind == UploadEventKind::arm_reset && trace[2].value == rom_base &&
          trace.back().kind == UploadEventKind::arm0_entry);
  require(trace[3].kind == UploadEventKind::bootcfg_read && trace[3].source == mcu_source &&
          trace[3].address == bootcfg_address && trace[3].value == sample.pins);
  require(trace[4].kind == UploadEventKind::ptcmd_read && trace[4].source == mcu_source &&
          trace[4].address == sample.ptcmd_address && trace[4].value == sample.idle_ptcmd &&
          trace[4].clock > trace[3].clock);
  for (std::size_t i = 0; i < words.size(); ++i) {
    const auto &entry = trace[i + 5];
    require(entry.kind == UploadEventKind::flash_word && entry.source == mcu_source &&
            entry.address == sample.controller_address && entry.value == words[i]);
    require(entry.clock > trace[i + 4].clock);
  }
}

void check_paired_flash(const std::filesystem::path &spec, std::span<const std::byte> loader) {
  require(loader.size() <= rom_bytes);
  std::vector<std::byte> rom(rom_bytes);
  std::ranges::copy(loader, rom.begin());
  std::vector<std::byte> flash(lead_a1::SpiNorLink::capacity);
  constexpr unsigned int start = 0x125;
  constexpr std::size_t word_size = 4;
  constexpr std::uint32_t local_word = 0xe3a0202a;
  constexpr std::uint32_t shared_word = 0xa55aa55a;
  constexpr std::uint32_t code_word = 0x11223344;
  put_fixture_word(std::span(flash).subspan(start), local_word);
  put_fixture_word(std::span(flash).subspan(start + word_size), shared_word);
  put_fixture_word(std::span(flash).subspan(start + (2 * word_size)), code_word);
  const auto payload = std::span(flash).subspan(start, 3 * word_size);
  const auto code_image = payload.last(word_size);
  const ArmSections expected{.shared = payload.subspan(word_size, word_size),
                             .local = payload.first(word_size)};
  constexpr std::array<FlashBootSample, 2> samples{{{.pins = 0xa50d,
                                                     .controller_address = spi0_base,
                                                     .ptcmd_address = 0x01c10120,
                                                     .idle_ptcmd = 0},
                                                    {.pins = 0x5a4e,
                                                     .controller_address = spi1_base,
                                                     .ptcmd_address = 0x01e27120,
                                                     .idle_ptcmd = 1}}};
  constexpr PscSamples readbacks{samples[0].idle_ptcmd, samples[1].idle_ptcmd};
  const auto run = [&](unsigned int controller, PscSamples idle_ptcmd, std::uint32_t command) {
    std::array<std::byte, arm0_entry - reset_vector> vectors{};
    constexpr std::uint32_t vector_branch = 0xeaff7ffe;
    put_fixture_word(vectors, vector_branch);
    put_fixture_word(std::span(vectors).subspan(2 * word_size), start);
    put_fixture_word(std::span(vectors).subspan(3 * word_size), command);
    Fixture fixture(code_image);
    map_reset(fixture,
              {.vectors = vectors,
               .rom = rom,
               .flash = flash,
               .flash_controller = controller,
               .boot_pins = samples[controller].pins,
               .idle_ptcmd = idle_ptcmd,
               .timer_clock = std::nullopt,
               .panel_inputs = std::nullopt});
    require(!fixture.memory.peek(arm0_entry) && !fixture.memory.peek(shared_base) &&
            !fixture.memory.peek(code));
    lead_a1::Arm arm(fixture.memory, spec, reset_state(), reset_system());
    return with_paired_board(fixture, arm, true, expected, [&](PairedUploaderRun &board) {
      constexpr unsigned int event_limit = 5000;
      for (unsigned int i = 0; i < event_limit && !board.entered_arm0; ++i) { board.dispatch(); }
      constexpr unsigned int expected_r2 = 42;
      require(board.entered_arm0 && arm.state().registers[2] == expected_r2 &&
              board.first.clocks == board.second.clocks && board.first.dma_words == 0 &&
              board.second.dma_words == 0 && fixture.transmitted.empty());
      check_spi_psc(fixture, controller);
    });
  };
  constexpr std::uint32_t read_command = 0x0300;
  for (unsigned int controller = 0; controller < 2; ++controller) {
    const auto first = run(controller, readbacks, read_command);
    check_flash_trace(first, samples[controller]);
    require(first == run(controller, readbacks, read_command));
    auto missing = readbacks;
    missing[controller].reset();
    try {
      static_cast<void>(run(controller, missing, read_command));
      throw std::logic_error("Accepted an unqualified PTCMD read");
    } catch (const std::runtime_error &error) {
      const std::string_view message(error.what());
      require(message.contains("Unqualified PSC PTCMD readback"));
      require(message.contains(controller == 0 ? "1c10120" : "1e27120"));
    }
  }
  try {
    constexpr std::uint32_t unsupported_read = 0x0b00;
    static_cast<void>(run(0, readbacks, unsupported_read));
  } catch (const std::runtime_error &error) {
    require(std::string_view(error.what()) == "Unsupported N25Q032 command 0xb");
    return;
  }
  throw std::logic_error("Accepted an unsupported flash command");
}

enum class SpiCheckMode : std::uint8_t {
  all,
  controllers,
  kernel,
  uploader,
  uploader_pulls,
  uploader_scheduled,
  reset_kernel,
  boot_entry,
  uploader_paired,
  uploader_first_block,
  uploader_arm0,
  uploader_arm0_ignore_l1_bit4,
  uploader_reset
};

struct SpiCheck {
  SpiCheckMode mode{SpiCheckMode::all};
  KernelCase selected{};
};

unsigned int check_index(std::string_view text) {
  unsigned int value{};
  const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), value);
  if (error != std::errc{} || end != text.data() + text.size() || value >= 2) {
    throw std::runtime_error("Original SPI check index must be0 or1");
  }
  return value;
}

std::optional<SpiCheckMode> early_arm_mode(int argc, std::string_view flag) {
  if (argc >= 7 && flag == "--uploader-reset") { return SpiCheckMode::uploader_reset; }
  if (argc < 5) { return {}; }
  if (flag == "--uploader-arm0") { return SpiCheckMode::uploader_arm0; }
  if (flag == "--uploader-arm0-ignore-l1-bit4") {
    return SpiCheckMode::uploader_arm0_ignore_l1_bit4;
  }
  return {};
}

SpiCheck check_mode(int argc, char **argv) {
  if (argc == 3) { return {}; }
  if (argc == 5 && std::string_view(argv[3]) == "--controllers") {
    return {.mode = SpiCheckMode::controllers, .selected = {.part = check_index(argv[4])}};
  }
  if (argc == 5 && std::string_view(argv[3]) == "--uploader-scheduled") {
    return {.mode = SpiCheckMode::uploader_scheduled, .selected = {.part = check_index(argv[4])}};
  }
  if (argc >= 5) {
    if (const auto mode = early_arm_mode(argc, argv[3])) {
      return {.mode = *mode, .selected = {.part = check_index(argv[4])}};
    }
  }
  if (argc == 5 && std::string_view(argv[3]) == "--uploader-first-block") {
    return {.mode = SpiCheckMode::uploader_first_block, .selected = {.part = check_index(argv[4])}};
  }
  if (argc == 5 && std::string_view(argv[3]) == "--uploader-paired") {
    return {.mode = SpiCheckMode::uploader_paired, .selected = {.part = check_index(argv[4])}};
  }
  if (argc == 5 && (std::string_view(argv[3]) == "--uploader" ||
                    std::string_view(argv[3]) == "--uploader-pulls")) {
    return {.mode = std::string_view(argv[3]) == "--uploader" ? SpiCheckMode::uploader
                                                              : SpiCheckMode::uploader_pulls,
            .selected = {.part = check_index(argv[4])}};
  }
  if (argc == 6 && std::string_view(argv[3]) == "--boot-entry") {
    return {.mode = SpiCheckMode::boot_entry,
            .selected = {.part = check_index(argv[4]), .channel = check_index(argv[5])}};
  }
  if (argc == 6 &&
      (std::string_view(argv[3]) == "--kernel" || std::string_view(argv[3]) == "--reset-kernel")) {
    return {.mode = std::string_view(argv[3]) == "--kernel" ? SpiCheckMode::kernel
                                                            : SpiCheckMode::reset_kernel,
            .selected = {.part = check_index(argv[4]), .channel = check_index(argv[5])}};
  }
  throw std::runtime_error(
      "Usage: original-spi-test spec images "
      "[--controllers part | --kernel part channel | --uploader part | "
      "--uploader-pulls part | --uploader-scheduled part | --reset-kernel part channel | "
      "--boot-entry part channel | --uploader-paired part | --uploader-first-block part | "
      "--uploader-arm0 part [--arm0-high-vectors] [handoff] "
      "[--psc0-handoff spi0-state pru-state ptcmd] "
      "[--timer-reset period first-edge] [--panel-inputs select1-byte bank4-halfword] | "
      "--uploader-arm0-ignore-l1-bit4 part [--arm0-high-vectors] [handoff] "
      "[--psc0-handoff spi0-state pru-state ptcmd] "
      "[--timer-reset period first-edge] [--panel-inputs select1-byte bank4-halfword] | "
      "--uploader-reset part vectors rom [spi-controller flash | "
      "--bootcfg hex [--boot-flash flash]] [--ptcmd psc0-hex-or-unknown psc1-hex-or-unknown] "
      "[--sharc-release dsp0-tick dsp1-tick] [--timer-reset period first-edge] "
      "[--panel-inputs select1-byte bank4-halfword]]\n"
      "Synthetic fixture: original-spi-test spec --paired-reset-fixture");
}

void check_part(const SpiCheck &check,
                std::span<const std::byte> image,
                const std::filesystem::path &spec,
                unsigned int part) {
  const auto placement = placements[part];
  if (check.mode == SpiCheckMode::uploader_paired) {
    static_cast<void>(original_paired_uploader(image, spec, part, false));
    return;
  }
  if (check.mode == SpiCheckMode::uploader_first_block) {
    const auto first = original_paired_uploader(image, spec, part, true);
    require(first == original_paired_uploader(image, spec, part, true));
    std::cout << "Part " << part << ": identical paired uploader traces (" << first.size()
              << " events) through the first original runtime SPI block\n";
    return;
  }
  if (check.mode == SpiCheckMode::uploader_scheduled || check.mode == SpiCheckMode::all) {
    constexpr std::array<ScheduledReference, 4> references{{{.latch = std::nullopt},
                                                            {.latch = true},
                                                            {.latch = false},
                                                            {.latch = false, .dsp_period = 2}}};
    for (const auto reference : references) {
      original_uploader_handshake(image, spec, part, true, reference);
    }
    if (check.mode == SpiCheckMode::uploader_scheduled) { return; }
  }
  if (check.mode == SpiCheckMode::reset_kernel || check.mode == SpiCheckMode::boot_entry) {
    reset_kernel_transfer(image,
                          spec,
                          check.selected,
                          check.mode == SpiCheckMode::boot_entry ? KernelEntry::spi_boot
                                                                 : KernelEntry::software);
    return;
  }
  if (check.mode == SpiCheckMode::uploader || check.mode == SpiCheckMode::uploader_pulls ||
      check.mode == SpiCheckMode::all) {
    original_uploader_handshake(image, spec, part, check.mode == SpiCheckMode::uploader_pulls);
    if (check.mode != SpiCheckMode::all) { return; }
    original_uploader_handshake(image, spec, part, true);
  }
  if (check.mode != SpiCheckMode::kernel) {
    original_spi_power(image, spec, part);
    original_pru_power(image, spec, part);
    original_timers(image, spec, part);
    original_panel_probe(image, spec, part);
    Fixture fixture(image, placement);
    controllers(fixture, spec, placement);
    static_cast<void>(factory(fixture, spec, placement, false));
    const auto endpoint = factory(fixture, spec, placement, true);
    transport(fixture, spec, placement, endpoint);
    std::cout << "Part " << part
              << ": original SPI controllers/format/factory/heap/GPIO and transport"
                 " execute against clocked serial loopback and real buffer backpressure\n";
  }
  if (check.mode == SpiCheckMode::controllers) { return; }
  for (unsigned int channel = 0; channel < 2; ++channel) {
    if (check.mode == SpiCheckMode::kernel && channel != check.selected.channel) { continue; }
    if (check.mode == SpiCheckMode::all) {
      reset_kernel_transfer(image, spec, {.part = part, .channel = channel});
      reset_kernel_transfer(image, spec, {.part = part, .channel = channel}, KernelEntry::spi_boot);
    }
    kernel_transfer(image, spec, {.part = part, .channel = channel});
  }
}

std::vector<std::byte> read_boot_input(const std::filesystem::path &path, std::size_t expected) {
  if (std::filesystem::file_size(path) != expected) {
    throw std::invalid_argument(path.string() + " must contain exactly " +
                                std::to_string(expected) + " bytes");
  }
  return read_image(path);
}

template <typename UInt> UInt parse_boot_hex(std::string_view raw, const char *diagnostic) {
  if (raw.starts_with("0x") || raw.starts_with("0X")) { raw.remove_prefix(2); }
  UInt value{};
  constexpr int hexadecimal = 16;
  const auto [end, error] =
      std::from_chars(raw.data(), raw.data() + raw.size(), value, hexadecimal);
  if (error != std::errc{} || end != raw.data() + raw.size()) {
    throw std::invalid_argument(diagnostic);
  }
  return value;
}

struct ResetOptions {
  std::optional<std::uint16_t> pins;
  std::vector<std::byte> flash;
  unsigned int controller{};
  PscSamples idle_ptcmd{};
  DspReleaseTicks dsp_release{};
  std::optional<TimerClock> timer_clock;
  std::optional<PanelInputs> panel_inputs;
};

std::optional<std::uint32_t> parse_ptcmd(std::string_view raw) {
  if (raw == "unknown") { return {}; }
  return parse_boot_hex<std::uint32_t>(raw,
                                       "PTCMD sample must be a 32-bit hexadecimal word or unknown");
}

lead_a1::ModuleState parse_module_state(std::string_view raw) {
  constexpr auto message = "PSC module state must be a value from 0 to 3";
  const auto value = parse_boot_hex<unsigned int>(raw, message);
  if (value > static_cast<unsigned int>(lead_a1::ModuleState::enabled)) {
    throw std::invalid_argument(message);
  }
  return static_cast<lead_a1::ModuleState>(value);
}

struct Arm0Options {
  std::vector<std::byte> handoff;
  std::optional<Psc0Handoff> psc0;
  std::optional<TimerClock> timer_clock;
  std::optional<PanelInputs> panel_inputs;
  bool high_vectors{};
};

template <typename UInt>
std::optional<UInt> parse_panel_sample(std::string_view raw, const char *diagnostic) {
  if (raw == "unknown") { return {}; }
  return parse_boot_hex<UInt>(raw, diagnostic);
}

std::optional<PanelInputs> read_panel_option(std::span<char *const> &arguments) {
  constexpr std::size_t panel_arguments = 3;
  if (arguments.size() < panel_arguments) { return {}; }
  const auto tail = arguments.last<panel_arguments>();
  if (std::string_view(tail.front()) != "--panel-inputs") { return {}; }
  const PanelInputs inputs{
      .select_one = parse_panel_sample<std::uint8_t>(
          tail[1], "CS2 selector 01 sample must be a hexadecimal byte or unknown"),
      .gpio_bank4 = parse_panel_sample<std::uint16_t>(
          tail[2], "GPIO bank 4 sample must be a hexadecimal halfword or unknown")};
  arguments = arguments.first(arguments.size() - tail.size());
  return inputs;
}

std::uint64_t parse_board_tick(std::string_view raw) {
  std::uint64_t tick{};
  const auto [end, error] = std::from_chars(raw.data(), raw.data() + raw.size(), tick);
  if (error != std::errc{} || end != raw.data() + raw.size()) {
    throw std::invalid_argument("Board tick must be an unsigned decimal integer");
  }
  return tick;
}

std::optional<TimerClock> read_timer_option(std::span<char *const> &arguments) {
  constexpr std::size_t timer_arguments = 3;
  if (arguments.size() < timer_arguments) { return {}; }
  const auto tail = arguments.last<timer_arguments>();
  if (std::string_view(tail.front()) != "--timer-reset") { return {}; }
  const TimerClock clock{.period = parse_board_tick(tail[1]),
                         .first_edge = parse_board_tick(tail[2])};
  arguments = arguments.first(arguments.size() - tail.size());
  return clock;
}

Arm0Options read_arm0_options(std::span<char *const> arguments) {
  Arm0Options options;
  options.panel_inputs = read_panel_option(arguments);
  options.timer_clock = read_timer_option(arguments);
  if (!arguments.empty() && std::string_view(arguments.front()) == "--arm0-high-vectors") {
    options.high_vectors = true;
    arguments = arguments.subspan(1);
  }
  if (!arguments.empty() && !std::string_view(arguments.front()).starts_with("--")) {
    options.handoff = read_boot_input(arguments.front(), handoff_bytes);
    arguments = arguments.subspan(1);
  }
  if (arguments.empty()) { return options; }
  if (arguments.size() != 4 || std::string_view(arguments.front()) != "--psc0-handoff") {
    throw std::invalid_argument("Expected --psc0-handoff <spi0-state> <pru-state> <ptcmd>");
  }
  options.psc0 = Psc0Handoff{
      .modules = {.spi = parse_module_state(arguments[1]), .pru = parse_module_state(arguments[2])},
      .idle_ptcmd = parse_ptcmd(arguments[3])};
  return options;
}

ResetOptions read_reset_options(std::span<char *const> arguments) {
  ResetOptions options;
  options.panel_inputs = read_panel_option(arguments);
  options.timer_clock = read_timer_option(arguments);
  constexpr std::size_t samples_argument_count = 3;
  if (arguments.size() >= samples_argument_count) {
    const auto tail = arguments.last<samples_argument_count>();
    if (std::string_view(tail.front()) == "--sharc-release") {
      options.dsp_release = {parse_board_tick(tail[1]), parse_board_tick(tail[2])};
      arguments = arguments.first(arguments.size() - tail.size());
    }
  }
  if (arguments.size() >= samples_argument_count) {
    const auto tail = arguments.last<samples_argument_count>();
    if (std::string_view(tail.front()) == "--ptcmd") {
      options.idle_ptcmd = {parse_ptcmd(tail[1]), parse_ptcmd(tail[2])};
      arguments = arguments.first(arguments.size() - tail.size());
    }
  }
  if (arguments.empty()) { return options; }
  if ((arguments.size() == 2 || arguments.size() == 4) &&
      std::string_view(arguments.front()) == "--bootcfg") {
    options.pins = parse_boot_hex<std::uint16_t>(
        arguments[1], "BOOTCFG must be hexadecimal with bits 31:16 zero");
    if (arguments.size() == 2) { return options; }
    if (std::string_view(arguments[2]) != "--boot-flash") {
      throw std::invalid_argument("Expected --boot-flash after the BOOTCFG value");
    }
    const auto controller = lead_a1::spi_flash_boot_controller(*options.pins);
    if (!controller) { throw std::invalid_argument("BOOTCFG does not select SPI flash boot"); }
    options.flash = read_boot_input(arguments[3], lead_a1::SpiNorLink::capacity);
    options.controller = *controller;
    return options;
  }
  if (arguments.size() != 2 || std::string_view(arguments.front()).starts_with("--")) {
    throw std::invalid_argument(
        "Invalid reset options; check --ptcmd, --sharc-release, --timer-reset and --panel-inputs");
  }
  options.controller = check_index(arguments.front());
  options.flash = read_boot_input(arguments[1], lead_a1::SpiNorLink::capacity);
  return options;
}

void check_early_arm(const SpiCheck &check,
                     int argc,
                     char **argv,
                     const std::filesystem::path &prefix,
                     std::span<const std::byte> code_image) {
  const auto shared = read_image(prefix.string() + "-SRAM.bin");
  const auto local = read_image(prefix.string() + "-ARM0.bin");
  const ArmSections sections{.shared = shared, .local = local};
  const auto part = check.selected.part;
  const std::filesystem::path spec(argv[1]);
  if (check.mode == SpiCheckMode::uploader_reset) {
    const auto vectors = read_boot_input(argv[5], arm0_entry - reset_vector);
    const auto rom = read_boot_input(argv[6], rom_bytes);
    constexpr std::size_t first_reset_option = 7;
    const auto options = read_reset_options(
        std::span(argv, static_cast<std::size_t>(argc)).subspan(first_reset_option));
    const ResetImages inputs{.vectors = vectors,
                             .rom = rom,
                             .flash = options.flash,
                             .flash_controller = options.controller,
                             .boot_pins = options.pins,
                             .idle_ptcmd = options.idle_ptcmd,
                             .dsp_release = options.dsp_release,
                             .timer_clock = options.timer_clock,
                             .panel_inputs = options.panel_inputs};
    const auto first = original_paired_reset(code_image, spec, part, sections, inputs);
    require(first == original_paired_reset(code_image, spec, part, sections, inputs));
    std::cout << "Part " << part << ": identical paired traces from MCU reset (" << first.size()
              << " events) through the first original runtime SPI block\n";
    return;
  }
  constexpr std::size_t first_arm0_option = 5;
  const auto options =
      read_arm0_options(std::span(argv, static_cast<std::size_t>(argc)).subspan(first_arm0_option));
  const Arm0Image entry{.sections = sections,
                        .handoff = options.handoff,
                        .ignore_first_level_bit4 =
                            check.mode == SpiCheckMode::uploader_arm0_ignore_l1_bit4,
                        .high_vectors = options.high_vectors,
                        .psc0 = options.psc0,
                        .timer_clock = options.timer_clock,
                        .panel_inputs = options.panel_inputs};
  const auto first = original_paired_uploader(code_image, spec, part, true, entry);
  require(first == original_paired_uploader(code_image, spec, part, true, entry));
}

}

int main(int argc, char **argv) {
  try {
    if (argc == 3 && std::string_view(argv[2]) == "--paired-reset-fixture") {
      check_paired_reset(argv[1]);
      return 0;
    }
    if (argc == 4 && std::string_view(argv[2]) == "--paired-flash-fixture") {
      check_paired_flash(argv[1], read_image(argv[3]));
      return 0;
    }
    const auto check = check_mode(argc, argv);
    for (unsigned int part = 0; part < placements.size(); ++part) {
      if (check.mode != SpiCheckMode::all && part != check.selected.part) { continue; }
      const auto prefix = std::filesystem::path(argv[2]) / std::to_string(part);
      const auto image = read_image(prefix.string() + "-CODE.bin");
      if (check.mode == SpiCheckMode::uploader_arm0 ||
          check.mode == SpiCheckMode::uploader_arm0_ignore_l1_bit4 ||
          check.mode == SpiCheckMode::uploader_reset) {
        check_early_arm(check, argc, argv, prefix, image);
      } else {
        check_part(check, image, argv[1], part);
      }
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
