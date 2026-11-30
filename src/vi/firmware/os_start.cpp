// SPDX-License-Identifier: GPL-3.0-only
#include "vi/firmware/os_start.hpp"

#include "host/arm_native.hpp"
#include "vi/firmware/firmware.hpp"
#include "vi/firmware/image.hpp"
#include "vi/native_processors.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <ios>
#include <llvm/ADT/StringExtras.h>
#include <llvm/Support/SHA256.h>
#include <span>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace lead_a1 {
namespace {

constexpr auto bundle_sha256 = "16909837b32768833ceca047a2207f9bf8d9e303037cebc9c95a2cdaed99c9ec";
constexpr std::uint32_t shared_base = 0x80000000;
constexpr std::uint32_t code_base = 0xc0000000;
constexpr std::uint32_t local_base = 0xffff0000;
constexpr std::uint32_t arm0_entry = 0xffff0020;
constexpr std::size_t shared_size = 0x20000;
constexpr std::size_t code_size = 0x1000000;
constexpr std::size_t local_size = 0x2000;
constexpr std::uint32_t cache_invalidate_return = code_base + 0x14;
constexpr std::uint32_t cache_enable_return = code_base + 0x24;
constexpr std::uint32_t bss_init = code_base + 0x158;
constexpr std::uint32_t runtime_entry = code_base + 0x298;
constexpr std::uint32_t region_helper = code_base + 0x172218;
constexpr std::uint32_t icache_enable = 0x1000;

FirmwareImage load_os(std::span<const char> bundle) {
  llvm::SHA256 digest;
  digest.update(llvm::StringRef(bundle.data(), bundle.size()));
  if (llvm::toHex(digest.final(), true) != bundle_sha256) {
    throw std::invalid_argument("Expected the SHA-256 pinned Nord Lead A1 OS 1.36 bundle");
  }
  const auto bytes = std::as_bytes(bundle);
  const auto os = inspect_bundle(bytes).front();
  return decode_image(bytes.subspan(os.offset, os.length));
}

class OsRam {
public:
  explicit OsRam(const FirmwareImage &image) {
    stage(regions_[0], image.sections[0]);
    stage(regions_[1], image.sections[1]);
    stage(regions_[2], image.sections[2]);
  }

  [[nodiscard]] armv5::Memory memory() const { return {.regions = regions_}; }

  [[nodiscard]] std::span<const std::byte> code() const { return code_; }

  [[nodiscard]] std::span<const std::byte> arm0() const {
    return std::span(local_).subspan(arm0_entry - local_base);
  }

private:
  static void stage(const armv5::Memory::Region &region, const ImageSection &section) {
    if (section.load_address < region.address) {
      throw std::invalid_argument("OS section falls outside its VM RAM region");
    }
    const auto offset = section.load_address - region.address;
    if (offset > region.bytes.size() || section.bytes.size() > region.bytes.size() - offset) {
      throw std::invalid_argument("OS section falls outside its VM RAM region");
    }
    std::ranges::copy(section.bytes, region.bytes.subspan(offset).begin());
  }

  std::vector<std::byte> shared_ = std::vector<std::byte>(shared_size);
  std::vector<std::byte> code_ = std::vector<std::byte>(code_size);
  std::vector<std::byte> local_ = std::vector<std::byte>(local_size);
  std::array<armv5::Memory::Region, 3> regions_{
      {{.address = shared_base, .bytes = shared_},
       {.address = code_base, .bytes = code_, .executable = true},
       {.address = local_base, .bytes = local_, .executable = true}}};
};

armv5::NativeImage prepare_startup(const OsRam &ram) {
  constexpr std::uint32_t supervisor = armv5::CompileOptions::supervisor_mode;
  constexpr std::uint32_t abort = 0x17;
  constexpr std::uint32_t undef = 0x1b;
  constexpr std::uint32_t irq = 0x12;
  constexpr std::uint32_t fiq = 0x11;
  constexpr std::uint32_t system = 0x1f;
  const auto span = [&](std::uint32_t start, std::uint32_t end, const std::uint32_t &mode) {
    return armv5::CodeSpan{.address = start,
                           .bytes = ram.code().subspan(start - code_base, end - start),
                           .processor_modes = std::span(&mode, 1)};
  };
  constexpr std::size_t trampoline_bytes = 8;
  constexpr std::uint32_t instruction_bytes = 4;
  constexpr auto stack_return = code_base + 0xa4;
  const std::array initial{span(code_base, cache_enable_return, supervisor),
                           armv5::CodeSpan{.address = arm0_entry,
                                           .bytes = ram.arm0().first(trampoline_bytes),
                                           .processor_modes = {}}};
  const std::array initialized{span(cache_enable_return, code_base + 0x48, supervisor),
                               span(code_base + 0x48, code_base + 0x5c, abort),
                               span(code_base + 0x5c, code_base + 0x70, undef),
                               span(code_base + 0x70, code_base + 0x84, irq),
                               span(code_base + 0x84, code_base + 0x98, fiq),
                               span(code_base + 0x98, code_base + 0xac, system),
                               span(bss_init, runtime_entry, system),
                               span(region_helper, region_helper + instruction_bytes, system)};
  const std::array initial_entries{arm0_entry, code_base, cache_invalidate_return};
  const std::array initialized_entries{cache_enable_return, stack_return, bss_init, region_helper};
  armv5::Registers::System::Mapping mapping;
  mapping.control |= icache_enable;
  const std::array variants{
      armv5::CodeVariant{.spans = initial, .entries = initial_entries},
      armv5::CodeVariant{
          .id = 1, .spans = initialized, .entries = initialized_entries, .mapping = mapping}};
  const std::array transitions{
      armv5::CodeTransition{.address = cache_invalidate_return},
      armv5::CodeTransition{.destination_variant = 1, .address = cache_enable_return}};
  return prepare_arm({.identity = "lead-a1-os-1.36-arm0",
                      .variants = variants,
                      .layouts = {},
                      .transitions = transitions,
                      .interrupt_vectors = {}});
}

[[noreturn]] void fail(const armv5::State &state, std::uint32_t variant) {
  std::ostringstream message;
  message << "OS 1.36 ARM execution stopped at address 0x" << std::hex << state.fault.address
          << ", PC 0x" << state.registers.r.back() << std::dec << ", variant " << variant
          << ", after " << state.progress.instructions << " instructions: " << state.fault.reason;
  throw std::runtime_error(message.str());
}

}

void run_os(std::span<const char> bundle) {
  const OsRam ram(load_os(bundle));
  const auto image = prepare_startup(ram);
  NativeProcessors processors(ram.memory(), {}, {});
  auto &mcu = processors.mcu;
  mcu.reset(arm0_entry);
  std::uint32_t variant = 0;
  static_cast<void>(mcu.install(image, variant));
  constexpr std::uint64_t quantum = 100'000;
  while (true) {
    const auto result = mcu.run(quantum);
    if (result.execution == armv5::ExecutionState::transfer) {
      variant = mcu.state().transition.destination_variant;
      static_cast<void>(mcu.install(image, variant));
    } else if (result.execution != armv5::ExecutionState::ready ||
               result.progress.instructions == 0) {
      fail(mcu.state(), variant);
    }
  }
}

}
