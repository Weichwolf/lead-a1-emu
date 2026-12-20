// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"
#include "vi/board/audio_clock.hpp"
#include "vi/board/mcu_startup_io.hpp"
#include "vi/mcu/gpio.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <sharc/core.hpp>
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

  static void allow_gpio(McuStartupIo &board,
                         std::array<sharc::Core, 2> &dsps,
                         GpioSample sample,
                         std::uint64_t before) {
    constexpr unsigned int handshake_bank = 3;
    board.bind_dsps(dsps);
    board.gpio_.sample(handshake_bank, sample);
    const DspCadence cadence({.numerator = 1});
    board.pending_sharc_pair_ = McuStartupIo::PendingSharcPair{
        .window = {.before = before,
                   .advances = {{{.source = 0, .events = 1, .last = before - 1, .next = before}}},
                   .count = 1,
                   .cadences = {cadence, cadence, cadence}},
        .initial = {dsps[0].save(), dsps[1].save()},
        .progress = {}};
    allow(board, before);
  }

  static bool retains_gpio_grant(const McuStartupIo &board, std::uint64_t before) {
    return board.pending_sharc_pair_.has_value() && board.quiet_sharc_cut_ == before;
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
constexpr std::uint64_t next_timer_edge = 38;
constexpr std::uint64_t callback_offset = 2;
constexpr std::uint64_t arm_cut = 31;
constexpr std::uint32_t next_value = 5;

void require(bool condition, const char *detail) {
  if (!condition) { throw std::runtime_error(detail); }
}

using Code = std::array<std::byte, 5 * word_bytes>;

Code program(std::uint32_t load = 0xe5910000U) {
  const std::array words{
      0xe1a00000U, // NOP
      0xe1a00000U, // NOP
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

void check_gpio_input(const armv5::NativeImage &native, Code code, bool known) {
  constexpr std::uint16_t ready_flags = 0x000a;
  constexpr std::uint16_t all_pins = 0xffff;
  const auto sample = known ? GpioSample{.value = ready_flags, .known = all_pins} : GpioSample{};
  McuStartupIo board(PllResetCause::power_on);
  std::array<sharc::Core, 2> dsps;
  const std::array regions{armv5::Memory::Region{
      .address = entry, .bytes = code, .writable = false, .executable = true}};
  armv5::Core core({.regions = regions}, board.callbacks());
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto registers = core.registers();
  registers.r[1] = sharc_gpio_input;
  core.set_registers(registers);
  board.bind_core(core);
  PairedArmGrantFixture::allow_gpio(board, dsps, sample, arm_cut);
  constexpr std::uint64_t instructions = 4;
  board.publish_arm_grant(0, instructions);

  const auto result = core.run(instructions);
  if (known) {
    require(result.execution == armv5::ExecutionState::ready &&
                result.progress.instructions == instructions &&
                core.registers().r[0] == ready_flags && core.registers().r[2] == next_value &&
                !board.fault() && PairedArmGrantFixture::retains_gpio_grant(board, arm_cut),
            "The stable GPIO sample did not preserve the paired grant and ARM continuation");
  } else {
    require(result.execution == armv5::ExecutionState::fault && board.fault() &&
                PairedArmGrantFixture::stopped_at(board, callback_offset) &&
                !PairedArmGrantFixture::retains_gpio_grant(board, arm_cut),
            "Unknown GPIO input did not take the ordinary synchronized fault path");
  }
}

}
}

int main() try {
  const auto bytes = lead_a1::program();
  const auto native = lead_a1::compile(bytes);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge - 1, 0);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge, 1);
  lead_a1::check_early_access(native, bytes, lead_a1::timer_edge + 1, 1);
  constexpr std::uint32_t load_halfword = 0xe1d100b0U; // LDRH R0, [R1]
  const auto halfword = lead_a1::program(load_halfword);
  const auto halfword_native = lead_a1::compile(halfword);
  lead_a1::check_gpio_input(halfword_native, halfword, true);
  lead_a1::check_gpio_input(halfword_native, halfword, false);
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
