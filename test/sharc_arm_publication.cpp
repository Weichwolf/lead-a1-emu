// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <stdexcept>

namespace lead_a1 {

struct PairedArmIntervalFixture {
  static auto &receiver_memory(McuStartupIo &board) { return board.dsp_devices_.front().memory(); }

  static void enable_word_route(McuStartupIo &board) {
    constexpr std::uint32_t bank2_direction = 0x38;
    constexpr std::uint32_t bank2_set = 0x40;
    constexpr std::uint32_t select0 = 1U << 11;
    constexpr std::uint32_t all_inputs = 0xffff;
    board.gpio_.write({.address = bank2_set, .size = 2}, select0);
    board.gpio_.write({.address = bank2_direction, .size = 2}, all_inputs ^ select0);
    board.spi_bus_.release_receiver(board.dsp_devices_.front().spi());
    board.word_serial_cursor_ = 0;
  }

  static bool routed(const McuStartupIo &board) { return board.spi_bus_.routed(0); }

  static std::uint64_t peer_deadline(const McuStartupIo &board,
                                     std::uint64_t before,
                                     std::optional<unsigned> receiver = std::nullopt) {
    return board.sharc_peer_deadline(before, true, receiver);
  }

  static void allow(McuStartupIo &board, std::uint64_t before) {
    // Supply the exclusive cut that the two DSPs would publish.
    board.arm_io_deadline_ = before;
  }

  static bool stopped_at(const McuStartupIo &board, std::uint64_t cycle) {
    return board.arm_cycles_ == cycle && !board.arm_io_deadline_;
  }

  static bool mcasp_service_due(const McuStartupIo &board) { return board.mcasp_service_due_; }

  static void service_mcasp(McuStartupIo &board) { board.service_mcasp(); }

  static void allow_gpio(McuStartupIo &board, GpioSample sample, std::uint64_t before) {
    constexpr unsigned int handshake_bank = 3;
    allow(board, before);
    board.gpio_.sample(handshake_bank, sample);
  }

  static bool retains_sharc_grant(const McuStartupIo &board, std::uint64_t before) {
    return board.arm_io_deadline_ == before;
  }
};

namespace {

constexpr std::uint32_t entry = 0x1000;
constexpr std::uint32_t timer_period = 0x01c2001c;
constexpr std::uint32_t timer_control = 0x01c20020;
constexpr std::uint32_t timer_global = 0x01c20024;
constexpr std::uint32_t timer_counter = 0x01c20014;
constexpr std::uint32_t sharc_gpio_input = 0x01e2604a;
constexpr std::uint32_t timer34_continuous = 1U << 23;
constexpr std::size_t word_bytes = sizeof(std::uint32_t);
constexpr std::uint64_t timer_edge = 19;
constexpr std::uint64_t timer_limit = 1000;
constexpr std::uint64_t timer_match = timer_edge * timer_limit;
constexpr std::uint64_t callback_offset = 2;
constexpr std::uint64_t arm_cut = 31;
constexpr std::uint32_t next_value = 5;

void require(bool condition, const char *detail) {
  if (!condition) { throw std::runtime_error(detail); }
}

using Code = std::array<std::byte, 5 * word_bytes>;

Code program(std::uint32_t load = 0xe5910000U,
             std::array<std::uint32_t, 2> prefix = {0xe1a00000U, 0xe1a00000U}) {
  const std::array words{
      prefix[0],
      prefix[1],
      load,
      0xe3a02005U, // MOV R2, #5
      0xe1a00000U, // NOP
  };
  Code bytes{};
  constexpr unsigned int byte_bits = 8;
  for (std::size_t word = 0; word < words.size(); ++word) {
    for (std::size_t offset = 0; offset < word_bytes; ++offset) {
      bytes[(word * word_bytes) + offset] =
          static_cast<std::byte>(words[word] >> (offset * byte_bits));
    }
  }
  return bytes;
}

armv5::NativeImage compile(const Code &code) {
  const std::array entries{entry};
  const std::array spans{armv5::CodeSpan{.address = entry, .bytes = code, .processor_modes = {}}};
  const std::array variants{armv5::CodeVariant{.spans = spans, .entries = entries}};
  const std::array regions{
      armv5::RegionLayout{.address = entry, .size = code.size(), .executable = true}};
  const std::array layouts{armv5::VariantLayout{.regions = regions}};
  return prepare_arm({.identity = "owned-arm-sharc-publication",
                      .variants = variants,
                      .layouts = layouts,
                      .transitions = {},
                      .interrupt_vectors = {}});
}

void check_early_access(const armv5::NativeImage &native,
                        Code code,
                        std::uint64_t issue,
                        std::uint32_t expected) {
  McuStartupIo board(PllResetCause::power_on);
  const auto io = board.callbacks();
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, io);
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = timer_counter;
  core.set_registers(registers);

  constexpr auto timer_release = 6;
  require(io.write(io.owner, timer_global, word_bytes, timer_release) &&
              io.write(io.owner, timer_period, word_bytes, timer_limit) &&
              io.write(io.owner, timer_control, word_bytes, timer34_continuous),
          "The timer fixture could not start");
  board.bind_core(core);
  const auto bus_wait = issue - callback_offset;
  board.arm_boundary(bus_wait);
  require(board.next_event_cycle() == timer_match, "First compare changed phase");
  PairedArmIntervalFixture::allow(board, arm_cut);
  board.publish_arm_interval(0, arm_cut - bus_wait);

  const auto result = core.run_until(arm_cut - bus_wait);
  require(result.execution == armv5::ExecutionState::yielded && result.progress.instructions == 3 &&
              core.registers().r[2] == 0,
          "The ARM ran another instruction after the bus observer");
  require(core.registers().r[0] == expected && !board.fault() &&
              PairedArmIntervalFixture::stopped_at(board, issue),
          "The ARM callback did not see the board at its issue timestamp");
  require(board.next_event_cycle() == timer_match && board.periodic_dispatches().auxclk == 0,
          "The early callback moved the scheduled compare or dispatched a timer tick");

  board.arm_boundary(result.progress.base_cycles + bus_wait);
  const auto resumed = core.run_until(result.progress.base_cycles + 1);
  require(resumed.execution == armv5::ExecutionState::ready && resumed.progress.instructions == 1 &&
              core.registers().r[2] == next_value && !board.fault(),
          "ARM could not resume after the early board synchronization");
}

void check_spi_controller_ownership() {
  constexpr std::uint32_t bank4_direction = 0x01e26060;
  constexpr std::uint32_t bank4_set = 0x01e26068;
  constexpr std::uint32_t reset_line = 0x2000;
  constexpr std::uint32_t other_inputs = 0xdfff;
  constexpr std::uint32_t controller = 0x01c41000;
  constexpr auto halfword = sizeof(std::uint16_t);
  McuStartupIo board(PllResetCause::power_on);
  const auto io = board.callbacks();
  require(io.write(io.owner, bank4_set, halfword, reset_line) &&
              io.write(io.owner, bank4_direction, halfword, other_inputs),
          "Cannot release the SPI receivers");
  board.arm_boundary(0);
  require(!board.fault(), "SPI receiver release failed");
  // Receiver selection requires an idle DSP. A controller-only update
  // must leave an open DSP instruction untouched.
  auto &memory = PairedArmIntervalFixture::receiver_memory(board);
  memory.begin_instruction();
  require(io.write(io.owner, controller, word_bytes, 1), "SPI controller write failed");
  board.arm_boundary(1);
  require(!board.fault() && memory.active(), "ARM controller write entered the DSP");
  memory.abort_instruction();
}

void check_cs3_issue_order() {
  constexpr std::uint32_t second_port = 0x62000004;
  constexpr std::uint64_t arm_boundary = 100;
  constexpr std::uint64_t word_clocks = 64;
  constexpr auto cs3_at = arm_boundary + word_clocks;
  constexpr auto before = cs3_at + word_clocks;
  constexpr std::uint32_t word = 0x12345678;
  constexpr std::array midi{std::uint8_t{0x90}};
  for (const auto uart_clocks : {word_clocks, word_clocks - 1}) {
    McuStartupIo board(PllResetCause::power_on);
    PairedArmIntervalFixture::enable_word_route(board);
    const auto io = board.callbacks();
    require(io.write(io.owner, second_port, word_bytes, word), "CS3 fixture write failed");
    board.arm_boundary(arm_boundary);
    require(board.cs3_write_completion() == cs3_at &&
                PairedArmIntervalFixture::peer_deadline(board, before) == cs3_at &&
                PairedArmIntervalFixture::peer_deadline(board, before, 0) == before &&
                PairedArmIntervalFixture::peer_deadline(board, before, 1) == cs3_at + 1,
            "The addressed SHARC must issue before the same-time CS3 word with paired DMA fenced");

    const auto uart_at = arm_boundary + uart_clocks;
    board.queue_uart1_receive({.start = arm_boundary, .cycles_per_byte = uart_clocks}, midi);
    require(board.next_event_cycle() == uart_at &&
                PairedArmIntervalFixture::peer_deadline(board, before) == uart_at &&
                PairedArmIntervalFixture::peer_deadline(board, before, 0) == uart_at + 1 &&
                PairedArmIntervalFixture::peer_deadline(board, before, 1) == uart_at + 1,
            "UART delivery must fence shared DMA after permitting the concurrent DSP issues");
  }
}

void check_mcasp_dma_publication() {
  constexpr std::uint32_t fifo_control = 0x01d05010;
  constexpr std::uint32_t fifo_level = 0x01d05014;
  constexpr std::uint32_t fifo_port = 0x01d06000;
  constexpr std::uint32_t fifo_enabled_32_words = 0x12001;
  constexpr std::uint32_t transmit_parameter = 0x01c04060;
  constexpr std::uint32_t event_enable_set = 0x01c01030;
  constexpr std::uint32_t transmit_event = 1U << 3U;
  constexpr std::uint32_t ram_base = 0x100000;
  constexpr std::size_t fifo_words = 64;
  constexpr auto frame_words = fifo_words / 2;
  std::array<std::byte, fifo_words * word_bytes> ram{};
  const std::array regions{armv5::Memory::Region{.address = ram_base, .bytes = ram}};
  McuStartupIo board(PllResetCause::power_on);
  board.bind_mcasp_dma(regions);
  const auto io = board.callbacks();
  const auto write = [&io](std::uint32_t address, std::uint32_t value) {
    require(io.write(io.owner, address, word_bytes, value), "McASP fixture MMIO write failed");
  };
  const auto level = [&io] {
    std::uint32_t result{};
    require(io.read(io.owner, fifo_level, word_bytes, result), "McASP FIFO level read failed");
    return result;
  };
  write(fifo_control, fifo_enabled_32_words);
  require(PairedArmIntervalFixture::mcasp_service_due(board),
          "The FIFO write did not publish work");
  PairedArmIntervalFixture::service_mcasp(board);
  require(level() == 0 && !PairedArmIntervalFixture::mcasp_service_due(board),
          "A disabled EDMA channel retained polling work or modified the FIFO");

  constexpr unsigned int index_shift = 16;
  constexpr auto frame_bytes = frame_words * word_bytes;
  constexpr std::array<std::uint32_t, 8> transmit{
      0x3206, ram_base, (1U << index_shift) | frame_bytes, fifo_port, 0, 0xffff, frame_bytes, 2};
  auto parameter = transmit_parameter;
  for (const auto word : transmit) {
    write(parameter, word);
    parameter += word_bytes;
  }
  write(event_enable_set, transmit_event);
  require(PairedArmIntervalFixture::mcasp_service_due(board), "EDMA enable did not publish work");
  PairedArmIntervalFixture::service_mcasp(board);
  require(PairedArmIntervalFixture::mcasp_service_due(board) && level() == frame_words,
          "The first EDMA transfer did not publish the remaining request");
  PairedArmIntervalFixture::service_mcasp(board);
  require(level() == fifo_words && !PairedArmIntervalFixture::mcasp_service_due(board),
          "The second transfer did not fill the FIFO and retire its request");
}

void check_gpio_write(const armv5::NativeImage &native, Code code, bool release) {
  constexpr std::uint32_t bank2_clear = 0x01e26044;
  constexpr std::uint32_t bank3_set = 0x01e26042;
  constexpr std::uint32_t select0 = 1U << 11;
  constexpr std::uint64_t instructions = 4;
  McuStartupIo board(PllResetCause::power_on);
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[0] = release ? 1U : select0;
  registers.r[1] = release ? bank3_set : bank2_clear;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmIntervalFixture::enable_word_route(board);
  PairedArmIntervalFixture::allow(board, arm_cut);
  board.publish_arm_interval(0, instructions);
  auto &memory = PairedArmIntervalFixture::receiver_memory(board);
  if (!release) { memory.begin_instruction(); }
  const auto result = core.run_until(instructions);
  if (release) {
    require(!board.fault() && result.execution == armv5::ExecutionState::yielded &&
                PairedArmIntervalFixture::stopped_at(board, callback_offset),
            "A release write must publish FLAG0 at the ARM issue time");
  } else {
    require(!board.fault() && memory.active() && PairedArmIntervalFixture::routed(board) &&
                PairedArmIntervalFixture::retains_sharc_grant(board, arm_cut) &&
                result.execution == armv5::ExecutionState::ready &&
                core.registers().r[2] == next_value,
            "An ARM SPI route write interrupted native execution");
    memory.abort_instruction();
  }
}

void check_gpio_input(const armv5::NativeImage &native, Code code, bool known) {
  constexpr std::uint16_t ready_flags = 0x000a;
  constexpr std::uint16_t all_pins = 0xffff;
  const auto sample = known ? GpioSample{.value = ready_flags, .known = all_pins} : GpioSample{};
  McuStartupIo board(PllResetCause::power_on);
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = sharc_gpio_input;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmIntervalFixture::allow_gpio(board, sample, arm_cut);
  constexpr std::uint64_t instructions = 4;
  board.publish_arm_interval(0, instructions);

  const auto result = core.run_until(instructions);
  if (known) {
    require(result.execution == armv5::ExecutionState::yielded &&
                core.registers().r[0] == ready_flags && !board.fault() &&
                PairedArmIntervalFixture::stopped_at(board, callback_offset),
            "A GPIO observation did not publish the SHARC inputs at the ARM issue time");
  } else {
    require(result.execution == armv5::ExecutionState::fault && board.fault() &&
                PairedArmIntervalFixture::stopped_at(board, callback_offset) &&
                !PairedArmIntervalFixture::retains_sharc_grant(board, arm_cut),
            "Unknown GPIO input did not take the ordinary synchronized fault path");
  }
}

void check_interrupt_publication(const armv5::NativeImage &native, Code code, bool pending) {
  constexpr std::uint32_t global_enable = 0xfffee010;
  constexpr std::uint32_t set_pending = 0xfffee020;
  constexpr std::uint32_t enable_source = 0xfffee028;
  constexpr std::uint32_t enable_host = 0xfffee034;
  constexpr std::uint64_t instructions = 4;
  McuStartupIo board(PllResetCause::power_on);
  const auto io = board.callbacks();
  require(io.write(io.owner, enable_source, word_bytes, 0) &&
              io.write(io.owner, enable_host, word_bytes, 0) &&
              (!pending || io.write(io.owner, set_pending, word_bytes, 0)),
          "Cannot prepare the ARM interrupt source");
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, io);
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[0] = 1;
  registers.r[1] = global_enable;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmIntervalFixture::allow(board, arm_cut);
  board.publish_arm_interval(0, instructions);
  const auto result = core.run_until(instructions, board.interrupt_lines());
  require(!board.fault() && board.interrupt_lines().fiq == pending,
          "The ARM interrupt output disagrees with source zero");
  if (pending) {
    require(result.execution == armv5::ExecutionState::yielded &&
                result.progress.instructions == 3 && core.registers().r[2] == 0 &&
                PairedArmIntervalFixture::stopped_at(board, callback_offset),
            "An FIQ change must stop execution before the successor");
  } else {
    require(result.execution == armv5::ExecutionState::ready &&
                result.progress.instructions == instructions &&
                core.registers().r[2] == next_value &&
                PairedArmIntervalFixture::retains_sharc_grant(board, arm_cut),
            "An unchanged interrupt output shortened the ARM interval");
  }
}

void check_i2c_transfer(const armv5::NativeImage &native, Code code, bool start) {
  constexpr std::uint32_t mode = 0x01c22024;
  constexpr std::uint32_t count = 0x01c22014;
  constexpr std::uint32_t release = 0x20;
  constexpr std::uint32_t transmit = 0x2620;
  constexpr std::uint64_t instructions = 4;
  McuStartupIo board(PllResetCause::power_on);
  const auto io = board.callbacks();
  require(io.write(io.owner, mode, word_bytes, release) && io.write(io.owner, count, word_bytes, 1),
          "Cannot configure I2C transfer");
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, io);
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[0] = start ? transmit : 2U;
  registers.r[1] = start ? mode : count;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmIntervalFixture::allow(board, arm_cut);
  board.publish_arm_interval(0, instructions);
  const auto result = core.run_until(instructions, board.interrupt_lines());
  require(!board.fault(), "I2C transfer faulted");
  if (start) {
    require(result.execution == armv5::ExecutionState::yielded &&
                result.progress.instructions == 3 && core.registers().r[2] == 0 &&
                PairedArmIntervalFixture::stopped_at(board, callback_offset),
            "I2C start missed its scheduling boundary");
  } else {
    require(result.execution == armv5::ExecutionState::ready &&
                result.progress.instructions == instructions &&
                core.registers().r[2] == next_value &&
                PairedArmIntervalFixture::retains_sharc_grant(board, arm_cut),
            "I2C count write interrupted private ARM work");
  }
}

struct StatusRegister {
  std::uint32_t address;
  std::uint32_t reset;
};

void check_controller_status(const armv5::NativeImage &native, Code code, StatusRegister status) {
  constexpr std::uint64_t instructions = 4;
  McuStartupIo board(PllResetCause::power_on);
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = status.address;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmIntervalFixture::allow(board, arm_cut);
  board.publish_arm_interval(0, instructions);

  const auto result = core.run_until(instructions, board.interrupt_lines());
  require(result.execution == armv5::ExecutionState::ready &&
              result.progress.instructions == instructions &&
              core.registers().r[0] == status.reset && core.registers().r[2] == next_value &&
              !board.fault() && PairedArmIntervalFixture::retains_sharc_grant(board, arm_cut),
          "Local ARM I/O changed the result or ended the independent SHARC grant");
}

}
}

int main() try {
  const auto bytes = lead_a1::program();
  const auto native = lead_a1::compile(bytes);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge - 1, 0);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge, 1);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge + 1, 1);
  lead_a1::check_spi_controller_ownership();
  lead_a1::check_cs3_issue_order();
  lead_a1::check_mcasp_dma_publication();
  constexpr std::uint32_t store_word = 0xe5810000U; // STR R0, [R1]
  const auto store = lead_a1::program(store_word);
  const auto writer = lead_a1::compile(store);
  lead_a1::check_i2c_transfer(writer, store, false);
  lead_a1::check_i2c_transfer(writer, store, true);
  lead_a1::check_interrupt_publication(writer, store, false);
  lead_a1::check_interrupt_publication(writer, store, true);
  constexpr std::uint32_t aintc_control = 0xfffee004;
  lead_a1::check_controller_status(native, bytes, {.address = aintc_control, .reset = 0});
  constexpr std::uint32_t store_halfword = 0xe1c100b0U; // STRH R0, [R1]
  const auto route = lead_a1::program(store_halfword);
  const auto router = lead_a1::compile(route);
  lead_a1::check_gpio_write(router, route, false);
  lead_a1::check_gpio_write(router, route, true);
  constexpr std::uint32_t load_halfword = 0xe1d100b0U; // LDRH R0, [R1]
  const auto halfword = lead_a1::program(load_halfword);
  const auto halfword_native = lead_a1::compile(halfword);
  lead_a1::check_gpio_input(halfword_native, halfword, true);
  lead_a1::check_gpio_input(halfword_native, halfword, false);
  constexpr std::array<std::uint32_t, 2> i2c_status{0x01c22008, 0x01e28008};
  for (const auto address : i2c_status) {
    constexpr std::uint32_t i2c_reset_status = 0x410;
    lead_a1::check_controller_status(
        native, bytes, {.address = address, .reset = i2c_reset_status});
  }
  constexpr std::uint32_t i2c_vector = 0x01c22028;
  constexpr std::uint32_t i2c_receive = 0x01c22018;
  lead_a1::check_controller_status(native, bytes, {.address = i2c_vector, .reset = 0});
  lead_a1::check_controller_status(native, bytes, {.address = i2c_receive, .reset = 0});
  constexpr std::uint32_t spi_buffer = 0x01c41040;
  constexpr std::uint32_t empty = 0x80000000;
  lead_a1::check_controller_status(native, bytes, {.address = spi_buffer, .reset = empty});
  constexpr auto spi_buffer_high = 0x01c41042;
  constexpr std::uint32_t spi_reset_status = 0x8000;
  lead_a1::check_controller_status(
      halfword_native, halfword, {.address = spi_buffer_high, .reset = spi_reset_status});
  constexpr std::array select_row{
      0xe3a00001U, // MOV R0, #1
      0xe5c10007U, // STRB R0, [R1, #7]
  };
  constexpr std::uint32_t read_row = 0xe5d10000U; // LDRB R0, [R1]
  const auto panel = lead_a1::program(read_row, select_row);
  constexpr std::uint32_t panel_port = 0x60000000;
  constexpr std::uint32_t row_one = 0x3f;
  lead_a1::check_controller_status(
      lead_a1::compile(panel), panel, {.address = panel_port, .reset = row_one});
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
