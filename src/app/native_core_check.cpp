// SPDX-License-Identifier: GPL-3.0-only
#include "app/native_core_check.hpp"

#include "host/arm_native.hpp"
#include "vi/dsp/board/sharc_worker.hpp"
#include "vi/dsp/sport_image_cache.hpp"
#include "vi/native_processors.hpp"

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <stdexcept>
#include <thread>
#include <utility>

namespace lead_a1 {
namespace {

constexpr std::uint32_t mcu_entry = 0x1000;
constexpr std::size_t mcu_second_offset = 8;
constexpr std::uint32_t mcu_second_entry = mcu_entry + mcu_second_offset;
constexpr std::uint32_t dsp_entry = 0x100;
constexpr std::uint32_t input_address = 0x4000;
constexpr std::uint32_t input_value = 0x1234;
constexpr std::size_t sharc_word_bytes = 6;
constexpr std::uint32_t sharc_register_window = 2;
constexpr std::uint32_t dsp_owner_pc = dsp_entry + 1 + sharc_register_window;
constexpr std::size_t sharc_check_words = 3 + sharc_register_window;
constexpr std::uint32_t flag1_level = 1U << 2;
constexpr std::uint32_t flag1_output = 1U << 3;

template <std::size_t Width> void put_word(std::byte *output, std::uint64_t word) {
  for (std::size_t i = 0; i < Width; ++i) { output[i] = static_cast<std::byte>(word >> (8 * i)); }
}

struct OwnedInput {
  unsigned int reads{};

  static bool
  read(void *owner, std::uint32_t address, unsigned int width, std::uint32_t &value) noexcept {
    if (address != input_address || width != 4) { return false; }
    ++static_cast<OwnedInput *>(owner)->reads;
    value = input_value;
    return true;
  }
};

void check_mcu(armv5::Core &core, const armv5::Memory::Region &program, const OwnedInput &input) {
  const std::array entries{mcu_entry};
  const std::array second_entries{mcu_second_entry};
  const std::array first{armv5::CodeSpan{.address = mcu_entry,
                                         .bytes = program.bytes.first(mcu_second_offset),
                                         .processor_modes = {}}};
  const std::array second{armv5::CodeSpan{.address = mcu_second_entry,
                                          .bytes = program.bytes.subspan(mcu_second_offset),
                                          .processor_modes = {}}};
  const std::array variants{
      armv5::CodeVariant{.spans = first, .entries = entries},
      armv5::CodeVariant{.id = 1, .spans = second, .entries = second_entries}};
  const std::array regions{
      armv5::RegionLayout{.address = mcu_entry, .size = program.bytes.size(), .executable = true}};
  const std::array layouts{armv5::VariantLayout{.regions = regions},
                           armv5::VariantLayout{.variant = 1, .regions = regions}};
  const std::array transitions{
      armv5::CodeTransition{.destination_variant = 1, .address = mcu_second_entry}};
  const auto native = prepare_arm({.identity = "lead-a1-owned-arm-check",
                                   .variants = variants,
                                   .layouts = layouts,
                                   .transitions = transitions,
                                   .interrupt_vectors = {}});
  static_cast<void>(core.install(native, 0));
  core.reset(mcu_entry);
  auto registers = core.registers();
  registers.r[1] = input_address;
  core.set_registers(registers);
  const auto first_result = core.run_until(3);
  if (first_result.execution != armv5::ExecutionState::transfer ||
      first_result.progress.instructions != 2 || core.state().transition.destination_variant != 1 ||
      core.registers().r[0] != input_value) {
    throw std::runtime_error("ARMv5 native variant transition failed: " +
                             first_result.fault.reason);
  }
  static_cast<void>(core.install(native, 1));
  const auto result = core.run_until(core.state().progress.base_cycles + 1);
  if (result.execution == armv5::ExecutionState::fault || result.progress.instructions != 1 ||
      core.registers().r[0] != input_value + 1 || input.reads != 1) {
    throw std::runtime_error("ARMv5 native check failed: " + result.fault.reason);
  }
}

struct OwnedDspProgram {
  explicit OwnedDspProgram(std::uint16_t marker) {
    // Classic ISA R0 immediate, two NOPs, BIT SET FLAGS and a latency NOP.
    constexpr std::uint64_t load_r0 = 0x0f0000000000;
    constexpr std::uint64_t set_flags = 0x140500000000;
    constexpr std::uint64_t nop = 0;
    constexpr std::size_t parcel_bits = 16;
    const std::array words{load_r0 | marker, nop, nop, set_flags | flag1_level, nop};
    sharc::CodeVariant variant;
    auto &span = variant.spans.emplace_back();
    span.address = dsp_entry;
    for (std::size_t index = 0; index < words.size(); ++index) {
      const auto word = words[index];
      put_word<sharc_word_bytes>(bytes.data() + (index * sharc_word_bytes), word);
      for (const auto shift : {2 * parcel_bits, parcel_bits, std::size_t{0}}) {
        span.parcels.push_back(static_cast<std::uint16_t>(word >> shift));
      }
    }
    variant.entries.push_back(dsp_entry);
    variant.owner_boundaries = {dsp_owner_pc};
    variant.layout.regions.push_back({.space = sharc::MemorySpace::program,
                                      .view = sharc::MemoryView::instruction,
                                      .first = dsp_entry,
                                      .count = sharc_check_words,
                                      .storage_id = 0,
                                      .byte_stride = sharc_word_bytes,
                                      .writable = false,
                                      .initialized = true});
    image.variants.push_back(std::move(variant));
  }

  [[nodiscard]] sharc::Memory memory() {
    return {.regions = {{.storage_id = 0, .bytes = bytes, .generation = 1}}, .io = {}};
  }

  std::array<std::byte, sharc_check_words * sharc_word_bytes> bytes{};
  sharc::CodeImage image;
};

void check_dsp(sharc::Core &core, const sharc::NativeImage &native, std::uint16_t marker) {
  core.reset(dsp_entry);
  static_cast<void>(core.install(native, 0));
  auto registers = core.registers();
  registers.flags = flag1_output;
  core.set_registers(registers);
  const auto result = core.run_until(core.state().progress.base_cycles + 1);
  if (result.has_fault || result.progress.instructions != 1 ||
      core.registers().pe[0].data[0][0] != (std::uint64_t{marker} << 8)) {
    throw std::runtime_error("SHARC native check failed: " + result.fault.detail);
  }
  const auto prefix = core.foreground_prefix();
  if (prefix != sharc_register_window) {
    throw std::runtime_error("SHARC foreground window lost its two prepared NOPs");
  }
  const auto grant = core.run_until_before_io(core.state().progress.base_cycles + prefix + 1);
  if (grant.has_fault || !grant.before_owner_io || grant.progress.instructions != prefix ||
      grant.progress.base_cycles != prefix || core.state().registers.pc != dsp_owner_pc ||
      core.flag_outputs() != flag1_output) {
    throw std::runtime_error("SHARC foreground grant missed its owner boundary: " +
                             grant.fault.detail);
  }
  const auto resumed = core.run_until(core.state().progress.base_cycles + 1);
  if (resumed.has_fault || resumed.progress.instructions != 1 ||
      resumed.progress.base_cycles != 1 || core.state().registers.pc != dsp_owner_pc + 1 ||
      core.flag_outputs() != flag1_output || core.foreground_prefix() != 0) {
    throw std::runtime_error("SHARC failed to retire the FLAG write at its owner boundary: " +
                             resumed.fault.detail);
  }
  const auto settled = core.run_until(core.state().progress.base_cycles + 1);
  if (settled.has_fault || settled.progress.instructions != 1 ||
      settled.progress.base_cycles != 1 || core.flag_outputs() != (flag1_output | flag1_level)) {
    throw std::runtime_error("SHARC FLAG did not reach the owner after the following clock: " +
                             settled.fault.detail);
  }
}

}

void check_native_cores() {
  constexpr std::uint32_t read = 0xe5910000;
  constexpr std::uint32_t branch = 0xeaffffff;
  constexpr std::uint32_t increment = 0xe2800001;
  constexpr std::uint32_t loop = 0xeafffffe;
  constexpr std::uint16_t first_marker = 17;
  constexpr std::uint16_t second_marker = 23;
  std::array<std::byte, 16> code{};
  put_word<4>(code.data(), read);
  put_word<4>(code.data() + 4, branch);
  put_word<4>(code.data() + 8, increment);
  put_word<4>(code.data() + 12, loop);
  const std::array regions{armv5::Memory::Region{
      .address = mcu_entry, .bytes = code, .writable = false, .executable = true}};
  OwnedInput input;
  OwnedDspProgram first(first_marker);
  OwnedDspProgram second(second_marker);
  NativeProcessors board({.regions = regions},
                         {.owner = &input, .read = OwnedInput::read},
                         {first.memory(), second.memory()});
  check_mcu(board.mcu, regions.front(), input);
  SportImageCache images;
  auto unbounded = first.image.variants.front();
  unbounded.owner_boundaries.clear();
  static_cast<void>(images.get(std::move(unbounded), {0}));
  const auto first_image = images.get(first.image.variants.front(), {0});
  const auto second_image = images.get(second.image.variants.front(), {0});

  struct Check {
    sharc::Core &core;
    const sharc::NativeImage &image;
    std::uint16_t marker;
    std::thread::id owner;
  };

  Check first_check{
      .core = board.dsps[0], .image = first_image, .marker = first_marker, .owner = {}};
  Check second_check{
      .core = board.dsps[1], .image = second_image, .marker = second_marker, .owner = {}};
  std::array<SharcWorker, 2> owners;
  const auto execute = [](void *context) {
    auto &item = *static_cast<Check *>(context);
    item.owner = std::this_thread::get_id();
    check_dsp(item.core, item.image, item.marker);
  };
  owners.front().submit({.context = &first_check, .execute = execute});
  owners.back().submit({.context = &second_check, .execute = execute});
  owners.front().complete();
  owners.back().complete();
  if (first_check.owner == second_check.owner || first_check.owner == std::this_thread::get_id() ||
      second_check.owner == std::this_thread::get_id()) {
    throw std::runtime_error("SHARC cores did not execute on distinct owners");
  }
  const auto cached = images.get(first.image.variants.front(), {0});
  Check replay{.core = board.dsps[0], .image = cached, .marker = first_marker, .owner = {}};
  owners.front().submit({.context = &replay, .execute = execute});
  owners.front().complete();
  if (replay.owner != first_check.owner) {
    throw std::runtime_error("SHARC replay changed its execution owner");
  }
}

}
