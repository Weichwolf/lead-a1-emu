// SPDX-License-Identifier: GPL-3.0-only
#include "host/arm_native.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <span>
#include <stdexcept>

namespace {

using Alignment = armv5::CompileOptions::DoublewordAlignment;
constexpr std::uint32_t entry = 0x1000;
constexpr std::uint32_t ram = 0x4000;
constexpr std::size_t slot = 4;
constexpr std::uint32_t first = 0x2468ace0;
constexpr std::uint32_t second = 0x13579bdf;
constexpr std::byte canary{0xcd};

void put(std::span<std::byte, 4> bytes, std::uint32_t value) {
  for (unsigned int index = 0; index < bytes.size(); ++index) {
    bytes[index] = static_cast<std::byte>(value >> (8 * index));
  }
}

void require(bool exact, const char *what) {
  if (!exact) { throw std::runtime_error(what); }
}

void verify(bool word_profile) {
  constexpr std::uint32_t strd = 0xe1c020f0;
  constexpr std::uint32_t ldrd = 0xe1c040d0;
  std::array<std::byte, 8> code{};
  put(std::span(code).first<4>(), strd);
  put(std::span(code).last<4>(), ldrd);
  std::array<std::byte, 16> data{};
  std::ranges::fill(data, canary);
  const std::array regions{
      armv5::Memory::Region{.address = entry, .bytes = code, .writable = false, .executable = true},
      armv5::Memory::Region{.address = ram, .bytes = data}};
  const std::array spans{armv5::CodeSpan{.address = entry, .bytes = code, .processor_modes = {}}};
  const std::array entries{entry};
  const std::array variants{armv5::CodeVariant{.spans = spans, .entries = entries}};
  const std::array ranges{
      armv5::RegionLayout{.address = entry, .size = code.size(), .executable = true},
      armv5::RegionLayout{.address = ram, .size = data.size(), .writable = true}};
  const std::array layouts{armv5::VariantLayout{.regions = ranges}};
  const armv5::CodeImage image{.identity = "owned-word-pair",
                               .variants = variants,
                               .layouts = layouts,
                               .transitions = {},
                               .interrupt_vectors = {}};
  const auto alignment = word_profile ? Alignment::word : Alignment::doubleword;
  const auto native =
      lead_a1::prepare_arm(image, {.callbacks = {}, .doubleword_alignment = alignment});
  armv5::Core core({.regions = regions});
  static_cast<void>(core.install(native, 0));
  core.reset(entry);
  auto initial = core.registers();
  initial.r[0] = ram + slot;
  initial.r[2] = first;
  initial.r[3] = second;
  core.set_registers(initial);
  auto expected = data;
  const auto result = core.run(2);
  if (word_profile) {
    put(std::span(expected).subspan<slot, 4>(), first);
    put(std::span(expected).subspan<slot + 4, 4>(), second);
    require(result.execution == armv5::ExecutionState::ready &&
                result.progress == armv5::Progress{.instructions = 2, .base_cycles = 4} &&
                core.registers().r[4] == first && core.registers().r[5] == second,
            "Word-aligned host preparation changed pair-transfer effects");
  } else {
    require(result.execution == armv5::ExecutionState::fault &&
                result.fault.address == ram + slot && result.progress == armv5::Progress{},
            "Default host preparation did not refuse the unaligned doubleword");
  }
  require(data == expected, "The pair transfer changed adjacent bytes");
}

}

int main() try {
  verify(false);
  verify(true);
  std::cout << "ARM pair-transfer profiles passed\n";
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
