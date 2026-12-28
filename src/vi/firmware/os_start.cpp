// SPDX-License-Identifier: GPL-3.0-only
#include "vi/firmware/os_start.hpp"

#include "vi/board/mcu_startup_io.hpp"
#include "vi/board/pru_runtime.hpp"
#include "vi/board/serial_eeprom.hpp"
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
#include <iostream>
#include <limits>
#include <llvm/ADT/StringExtras.h>
#include <llvm/Support/Endian.h>
#include <llvm/Support/SHA256.h>
#include <optional>
#include <ostream>
#include <sharc/core.hpp>
#include <span>
#include <sstream>
#include <stdexcept>
#include <utility>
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

  [[nodiscard]] std::optional<std::uint32_t> arm_word(std::uint32_t address) const {
    constexpr auto word_bytes = sizeof(std::uint32_t);
    if (address < os_code_base || address % word_bytes != 0) { return {}; }
    const auto offset = address - os_code_base;
    if (offset > code_.size() - word_bytes) { return {}; }
    return llvm::support::endian::read32le(code_.data() + offset);
  }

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

bool original_midi_listener(const OsRam &ram) {
  constexpr std::uint32_t parser_slot = 0xc0767fe8;
  constexpr std::uint32_t note_on = 0xc0163580;
  constexpr std::uint32_t note_off = 0xc0163508;
  constexpr std::uint32_t word_bytes = sizeof(std::uint32_t);
  const auto parser = ram.arm_word(parser_slot);
  if (!parser) { return false; }
  const auto listener = ram.arm_word(*parser);
  if (!listener) { return false; }
  const auto methods = ram.arm_word(*listener);
  return methods && ram.arm_word(*methods) == note_on &&
         ram.arm_word(*methods + word_bytes) == note_off;
}

void append_sharc_state(std::ostream &output, std::span<const sharc::Core> dsps) {
  constexpr std::uint32_t flag0 = 1U;
  constexpr std::uint32_t flag1 = 1U << 2;
  constexpr std::uint32_t flag1_output = flag1 << 1;
  for (std::size_t transport = 0; transport < dsps.size(); ++transport) {
    const auto &dsp = dsps[transport];
    const auto &dsp_state = dsp.state();
    const auto outputs = dsp.flag_outputs();
    output << "\nSHARC transport " << transport << " PC 0x" << std::hex << dsp_state.registers.pc
           << std::dec << " after " << dsp_state.progress.instructions
           << " instructions, FLAG0=" << ((dsp_state.registers.flags & flag0) != 0) << " FLAG1=";
    if ((outputs & flag1_output) != 0) {
      output << ((outputs & flag1) != 0);
    } else {
      output << "Hi-Z";
    }
  }
}

class OsHostSession {
public:
  OsHostSession(std::optional<OsHostIo> callbacks, McuStartupIo &board)
      : callbacks_(callbacks), board_(board) {
    if (!callbacks_) { return; }
    if (callbacks_->start == nullptr || callbacks_->poll == nullptr ||
        callbacks_->frame == nullptr) {
      throw std::invalid_argument("Host I/O requires start, poll and frame callbacks");
    }
    board_.select_audio_clock(callbacks_->sample_rate);
    board_.bind_board_trace(callbacks_->board_trace);
  }

  [[nodiscard]] bool needs_poll() const noexcept {
    return callbacks_ &&
           (!started_ || frame_pending_ ||
            (callbacks_->pending != nullptr && callbacks_->pending(callbacks_->owner)));
  }

  void poll(const OsRam &ram, const NativeProcessors &processors, std::uint64_t cycles) {
    if (!callbacks_ || !needs_poll()) { return; }
    if (started_) {
      frame_pending_ = false;
      callbacks_->poll(callbacks_->owner, board_, cycles);
      return;
    }
    const auto &registers = processors.mcu.state().registers;
    constexpr std::uint32_t foreground_link = 0xc0173ca0;
    foreground_entered_ |=
        registers.r.back() == os_foreground_entry && registers.r[14] == foreground_link;
    if (foreground_entered_ && board_.mcasp_streaming() && original_midi_listener(ram)) {
      callbacks_->start(callbacks_->owner);
      // PCM publication runs on the ARM owner. Defer host service until
      // the event has committed and the scheduler can accept new MIDI.
      board_.begin_playback(this, [](void *owner, const PcmOutputFrame &frame) noexcept {
        auto &session = *static_cast<OsHostSession *>(owner);
        session.callbacks_->frame(session.callbacks_->owner, frame);
        session.frame_pending_ = true;
      });
      started_ = true;
      std::clog << "OS 1.36 foreground and MIDI listener ready at board cycle " << cycles;
      append_sharc_state(std::clog, processors.dsps);
      std::clog << '\n';
      if (board_.direct_serial_words() != 0) {
        std::clog << "Direct serial at readiness words=" << board_.direct_serial_words()
                  << " pin_dispatches=" << board_.sharc_reference_serial_dispatches()
                  << " longest_native_interval=" << board_.longest_native_interval() << '\n';
      }
      std::clog << std::flush;
      callbacks_->poll(callbacks_->owner, board_, cycles);
    }
  }

private:
  std::optional<OsHostIo> callbacks_;
  McuStartupIo &board_;
  bool frame_pending_{};
  bool foreground_entered_{};
  bool started_{};
};

bool arm_interval_can_continue(const armv5::RunResult &result,
                               const McuStartupIo &io,
                               armv5::InterruptLines lines) {
  if (result.execution != armv5::ExecutionState::ready &&
      result.execution != armv5::ExecutionState::yielded) {
    return false;
  }
  // Installing a transfer can leave its arrival to the next native call.
  // Its sampled IRQ can then be eligible before any destination retirement.
  return result.progress.instructions != 0 ||
         (result.execution == armv5::ExecutionState::ready && io.ready_interrupt(lines));
}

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
  append_sharc_state(message, processors.dsps);
  const auto pru_pcs = io.pru_running_pcs();
  for (std::size_t index = 0; index < pru_pcs.size(); ++index) {
    if (const auto pc = pru_pcs[index]) {
      message << "\nPRU" << index << " running at word PC 0x" << std::hex << *pc << std::dec;
    }
  }
  throw std::runtime_error(message.str());
}

struct ArmInterval {
  std::uint64_t grant;
  armv5::InterruptLines lines;
};

void execute_arm_interval(NativeProcessors &processors,
                          McuStartupIo &io,
                          const OsHostSession &host_session,
                          const armv5::NativeImage &image,
                          std::uint32_t &variant,
                          ArmInterval interval) {
  auto &mcu = processors.mcu;
  const auto [grant, lines] = interval;
  // Changing native code partitions is local to the ARM owner. Keep the
  // published interval across transfers until a peer can observe an effect.
  const auto accesses = io.completed();
  while (true) {
    const auto result = mcu.run_until(grant, lines);
    if (result.execution != armv5::ExecutionState::transfer) {
      if (!arm_interval_can_continue(result, io, lines)) {
        io.drain_sharc_owners();
        fail(processors, variant, io);
      }
      break;
    }
    variant = mcu.state().transition.destination_variant;
    static_cast<void>(mcu.install(image, variant));
    const auto now = mcu.state().progress.base_cycles;
    if (now >= grant || result.progress.instructions == 0 || lines.irq || lines.fiq ||
        io.completed() != accesses || io.fault() || host_session.needs_poll()) {
      break;
    }
  }
}

}

void run_os(std::span<const char> bundle, std::optional<OsHostIo> host, EepromInput eeprom) {
  const OsRam ram(load_os(bundle));
  const auto [profile, panel] =
      host ? std::pair{OsArmProfile::a1r_application, PanelStartupInput::a1r_contact_scan}
           : std::pair{OsArmProfile::startup_reference, PanelStartupInput::reference};
  McuStartupIo io(
      PllResetCause::power_on, panel, {.eeprom = eeprom, .firmware_bundle = std::as_bytes(bundle)});
  OsHostSession host_session(host, io);
  auto image = prepare_os_arm(ram.code(), ram.arm0(), profile);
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
  std::uint64_t arm_bus_wait{};
  try {
    while (true) {
      const auto &state = mcu.state();
      auto cycles = state.progress.base_cycles + arm_bus_wait;
      io.arm_boundary(cycles);
      if (io.fault()) { fail(processors, variant, io); }
      if (const auto completion = io.cs3_write_completion()) {
        // The MMIO store has yielded. Advance peripheral clocks through the
        // asynchronous bus transfer before ARM can issue another access.
        io.arm_boundary(*completion);
        arm_bus_wait += *completion - cycles;
        cycles = *completion;
        if (io.fault()) { fail(processors, variant, io); }
      }
      host_session.poll(ram, processors, cycles);
      const auto lines = io.interrupt_lines();
      if (const auto request = io.ready_interrupt(lines)) {
        if (!irq_prepared) {
          // The guest has installed its vector and the SRAM callback code is available.
          image = prepare_os_irq(ram.arm_memory(), profile);
          if (profile == OsArmProfile::a1r_application) { variant = os_application_variant; }
          static_cast<void>(mcu.install(image, variant));
          irq_prepared = true;
        }
        mcu.interrupt(*request);
        continue;
      }
      const auto deadline = io.next_arm_event_cycle();
      const auto arm_now = state.progress.base_cycles;
      const auto grant = deadline ? *deadline - arm_bus_wait
                                  : std::numeric_limits<std::uint64_t>::max() - arm_bus_wait;
      io.publish_arm_interval(arm_now, grant);
      execute_arm_interval(
          processors, io, host_session, image, variant, {.grant = grant, .lines = lines});
    }
  } catch (...) {
    io.drain_sharc_owners();
    throw;
  }
}

}
