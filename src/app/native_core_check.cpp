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
constexpr std::uint64_t sharc_register_window = 2;
constexpr std::size_t sharc_check_words = 1 + sharc_register_window;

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
  const auto first_result = core.run(3);
  if (first_result.execution != armv5::ExecutionState::transfer ||
      first_result.progress.instructions != 2 || core.state().transition.destination_variant != 1 ||
      core.registers().r[0] != input_value) {
    throw std::runtime_error("ARMv5 native variant transition failed: " +
                             first_result.fault.reason);
  }
  static_cast<void>(core.install(native, 1));
  const auto result = core.run(1);
  if (result.execution == armv5::ExecutionState::fault || result.progress.instructions != 1 ||
      core.registers().r[0] != input_value + 1 || input.reads != 1) {
    throw std::runtime_error("ARMv5 native check failed: " + result.fault.reason);
  }
}

struct OwnedDspProgram {
  explicit OwnedDspProgram(std::uint16_t marker) {
    // Classic ISA load immediate into R0, followed by two NOPs.
    constexpr std::uint64_t load_r0 = 0x0f0000000000;
    constexpr std::uint16_t load_parcel = 0x0f00;
    put_word<sharc_word_bytes>(bytes.data(), load_r0 | marker);
    sharc::CodeVariant variant;
    variant.spans.push_back(
        {.address = dsp_entry, .parcels = {load_parcel, 0, marker, 0, 0, 0, 0, 0, 0}});
    variant.entries.push_back(dsp_entry);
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
  const auto result = core.run(1);
  if (result.has_fault || result.progress.instructions != 1 ||
      core.registers().pe[0].data[0][0] != (std::uint64_t{marker} << 8)) {
    throw std::runtime_error("SHARC native check failed: " + result.fault.detail);
  }
  const auto prefix = core.foreground_prefix();
  if (prefix != sharc_register_window) {
    throw std::runtime_error("SHARC foreground window lost its two prepared NOPs");
  }
  const auto grant = core.run_until(core.state().progress.base_cycles + prefix);
  if (grant.has_fault || grant.progress.instructions != prefix ||
      grant.progress.base_cycles != prefix ||
      core.state().registers.pc != dsp_entry + sharc_check_words) {
    throw std::runtime_error("SHARC foreground window retired incorrect work: " +
                             grant.fault.detail);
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
