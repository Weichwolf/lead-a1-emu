// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace lead_a1 {

struct PairedArmGrantFixture {
  static void allow(McuStartupIo &board, std::uint64_t before) {
    // Supply the exclusive cut that the two DSPs would publish. Use one
    // real timer event to validate the ARM side independently of both cores.
    board.quiet_sharc_cut_ = before;
  }

  static bool stopped_at(const McuStartupIo &board, std::uint64_t cycle) {
    return board.arm_cycles_ == cycle && !board.quiet_sharc_cut_;
  }

  static bool mcasp_service_due(const McuStartupIo &board) { return board.mcasp_service_due_; }

  static void service_mcasp(McuStartupIo &board) { board.service_mcasp(); }
};

namespace {

constexpr std::uint32_t entry = 0x1000;
constexpr std::uint32_t timer_period = 0x01c2001c;
constexpr std::uint32_t timer_control = 0x01c20020;
constexpr std::uint32_t timer_global = 0x01c20024;
constexpr std::uint32_t timer_counter = 0x01c20014;
constexpr std::uint32_t timer34_continuous = 1U << 23;
constexpr std::size_t word_bytes = sizeof(std::uint32_t);
constexpr std::uint64_t timer_edge = 19;
constexpr std::uint64_t next_timer_edge = 38;
constexpr std::uint64_t callback_offset = 2;
constexpr std::uint64_t arm_cut = 31;
constexpr std::uint32_t next_value = 5;

void require(bool condition, const char *detail) {
  if (!condition) { throw std::runtime_error(detail); }
}

using Code = std::array<std::byte, 5 * word_bytes>;

Code program() {
  constexpr std::array words{
      0xe1a00000U, // NOP
      0xe1a00000U, // NOP
      0xe5910000U, // LDR R0, [R1]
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
  constexpr auto timer_limit = 1000;
  require(io.write(io.owner, timer_global, word_bytes, timer_release) &&
              io.write(io.owner, timer_period, word_bytes, timer_limit) &&
              io.write(io.owner, timer_control, word_bytes, timer34_continuous),
          "The timer fixture could not start");
  board.bind_core(core);
  const auto bus_wait = issue - callback_offset;
  board.arm_boundary(bus_wait);
  require(board.next_event_cycle() == timer_edge, "First timer event changed phase");
  PairedArmGrantFixture::allow(board, arm_cut);
  board.publish_arm_grant(0, arm_cut - bus_wait);

  const auto result = core.run_until(arm_cut - bus_wait);
  require(result.execution == armv5::ExecutionState::yielded && result.progress.instructions == 3 &&
              core.registers().r[2] == 0,
          "The ARM ran another instruction after the bus observer");
  require(core.registers().r[0] == expected && !board.fault() &&
              PairedArmGrantFixture::stopped_at(board, issue),
          "The ARM callback did not see the board at its issue timestamp");
  require(board.next_event_cycle() == (expected != 0 ? next_timer_edge : timer_edge),
          "The early callback retired the wrong board event");

  board.arm_boundary(result.progress.base_cycles + bus_wait);
  const auto resumed = core.run(1);
  require(resumed.execution == armv5::ExecutionState::ready && resumed.progress.instructions == 1 &&
              core.registers().r[2] == next_value && !board.fault(),
          "ARM could not resume after the early board synchronization");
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
  board.select_sharc_execution(true, {}, true);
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
  require(PairedArmGrantFixture::mcasp_service_due(board), "The FIFO write did not publish work");
  PairedArmGrantFixture::service_mcasp(board);
  require(level() == 0 && !PairedArmGrantFixture::mcasp_service_due(board),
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
  require(PairedArmGrantFixture::mcasp_service_due(board), "EDMA enable did not publish work");
  PairedArmGrantFixture::service_mcasp(board);
  require(PairedArmGrantFixture::mcasp_service_due(board) && level() == frame_words,
          "The first EDMA transfer did not publish the remaining request");
  PairedArmGrantFixture::service_mcasp(board);
  require(level() == fifo_words && !PairedArmGrantFixture::mcasp_service_due(board),
          "The second transfer did not fill the FIFO and retire its request");
}

}
}

int main() try {
  const auto bytes = lead_a1::program();
  const auto native = lead_a1::compile(bytes);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge - 1, 0);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge, 1);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge + 1, 1);
  lead_a1::check_mcasp_dma_publication();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
