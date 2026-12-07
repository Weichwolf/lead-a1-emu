// SPDX-License-Identifier: GPL-3.0-only
#include "vi/firmware/os_start.hpp"

#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/firmware/firmware.hpp"
#include "vi/firmware/image.hpp"
#include "vi/firmware/os_arm_profile.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/native_processors.hpp"

#include <algorithm>
#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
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
constexpr std::size_t shared_size = 0x20000;
constexpr std::size_t code_size = 0x1000000;
constexpr std::size_t local_size = 0x2000;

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

  [[nodiscard]] PruSystemRam pru_system_ram() const {
    return {{
        {.base = regions_[0].address, .bytes = regions_[0].bytes},
        {.base = regions_[1].address, .bytes = regions_[1].bytes},
    }};
  }

  [[nodiscard]] OsArmMemoryView arm_memory() const {
    return {.code = code_, .local = local_, .shared = shared_};
  }

  [[nodiscard]] std::span<const std::byte> arm0() const {
    return std::span(local_).subspan(os_arm0_entry - os_arm_local_base);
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
      {{.address = os_arm_shared_base, .bytes = shared_, .executable = true},
       {.address = os_code_base, .bytes = code_, .executable = true},
       {.address = os_arm_local_base, .bytes = local_, .executable = true}}};
};

[[noreturn]] void
fail(const NativeProcessors &processors, std::uint32_t variant, const McuStartupIo &io) {
  std::ostringstream message;
  const auto &state = processors.mcu.state();
  const auto &fault = io.fault();
  message << "OS 1.36 ARM ";
  if (fault) {
    if (fault->access.size != 0) {
      message << "MMIO " << fault->operation << " (" << fault->access.size << " bytes)";
    } else {
      message << fault->operation;
    }
    if (fault->access.size != 0 || fault->access.address != 0) {
      message << " at address 0x" << std::hex << fault->access.address;
    }
  } else {
    message << "execution stopped at address 0x" << std::hex << state.fault.address;
  }
  message << ", PC 0x" << std::hex << state.registers.r.back() << std::dec << ", variant "
          << variant << ", after " << state.progress.instructions << " instructions, "
          << state.progress.base_cycles << " base cycles and " << io.completed()
          << " completed MMIO accesses: ";
  if (fault && fault->cause) {
    try {
      std::rethrow_exception(fault->cause);
    } catch (const std::exception &error) { message << error.what(); }
  } else {
    message << (fault ? "unsupported device access" : state.fault.reason);
  }
  constexpr std::uint32_t flag0 = 1U;
  constexpr std::uint32_t flag1 = 1U << 2;
  constexpr std::uint32_t flag1_output = flag1 << 1;
  for (std::size_t transport = 0; transport < processors.dsps.size(); ++transport) {
    const auto &dsp = processors.dsps[transport];
    const auto &dsp_state = dsp.state();
    const auto outputs = dsp.flag_outputs();
    message << "\nSHARC transport " << transport << " PC 0x" << std::hex << dsp_state.registers.pc
            << std::dec << " after " << dsp_state.progress.instructions
            << " instructions, FLAG0=" << ((dsp_state.registers.flags & flag0) != 0) << " FLAG1=";
    if ((outputs & flag1_output) != 0) {
      message << ((outputs & flag1) != 0);
    } else {
      message << "Hi-Z";
    }
  }
  const auto pru_pcs = io.pru_running_pcs();
  for (std::size_t index = 0; index < pru_pcs.size(); ++index) {
    if (const auto pc = pru_pcs[index]) {
      message << "\nPRU" << index << " running at word PC 0x" << std::hex << *pc << std::dec;
    }
  }
  throw std::runtime_error(message.str());
}

}

void run_os(std::span<const char> bundle) {
  const OsRam ram(load_os(bundle));
  auto image = prepare_os_arm(ram.code(), ram.arm0());
  McuStartupIo io(PllResetCause::power_on);
  NativeProcessors processors(ram.memory(), io.callbacks(), {});
  auto &mcu = processors.mcu;
  io.bind_core(mcu);
  io.bind_dsps(processors.dsps);
  io.bind_pru_system_ram(ram.pru_system_ram());
  io.bind_mcasp_dma(ram.memory().regions);
  mcu.reset(os_arm0_entry);
  auto registers = mcu.registers();
  registers.system.mapping.control = os_arm0_control;
  mcu.set_registers(registers);
  std::uint32_t variant = 0;
  static_cast<void>(mcu.install(image, variant));
  bool irq_prepared = false;
  constexpr std::uint64_t quantum = 100'000;
  std::uint64_t arm_bus_wait{};
  while (true) {
    const auto cycles = mcu.state().progress.base_cycles + arm_bus_wait;
    io.arm_boundary(cycles);
    if (io.fault()) { fail(processors, variant, io); }
    if (const auto completion = io.cs3_write_completion()) {
      // The MMIO store has yielded. Advance peripheral clocks through the
      // asynchronous bus transfer before ARM can issue another access.
      io.arm_boundary(*completion);
      arm_bus_wait += *completion - cycles;
      if (io.fault()) { fail(processors, variant, io); }
    }
    if (const auto request = io.ready_interrupt()) {
      if (!irq_prepared) {
        // The guest has installed its vector and the SRAM callback code is available.
        image = prepare_os_irq(ram.arm_memory());
        static_cast<void>(mcu.install(image, variant));
        irq_prepared = true;
      }
      mcu.interrupt(*request);
      continue;
    }
    const auto deadline = io.next_event_cycle();
    const bool irq_line = io.interrupt_pending();
    const auto result = !irq_line && deadline ? mcu.run_until(*deadline - arm_bus_wait)
                                              : mcu.run(irq_line ? 1 : quantum);
    if (result.execution == armv5::ExecutionState::transfer) {
      variant = mcu.state().transition.destination_variant;
      static_cast<void>(mcu.install(image, variant));
    } else if ((result.execution != armv5::ExecutionState::ready &&
                result.execution != armv5::ExecutionState::yielded) ||
               result.progress.instructions == 0) {
      fail(processors, variant, io);
    }
  }
}

}
