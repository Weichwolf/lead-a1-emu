// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/pru_core.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

class ContactScanPort;
class PruControl;
class PruRam;
class PrussIntc;

struct PruDevices {
  PruControl &control;
  PruRam &instruction;
  PruRam &local;
  PruRam &peer;
  PrussIntc &interrupts;
  ContactScanPort &contacts;
};

struct PruRamWindow {
  std::uint32_t base{};
  std::span<std::byte> bytes;
};

using PruSystemRam = std::array<PruRamWindow, 2>;

class PruRuntime final : private PruBus {
public:
  explicit PruRuntime(PruDevices devices) noexcept : devices_(devices) {}

  void bind_system_ram(PruSystemRam ram) noexcept { system_ram_ = ram; }

  void reset() noexcept { core_.reset(); }

  [[nodiscard]] bool needs_clock() const noexcept;
  [[nodiscard]] bool polling();
  [[nodiscard]] bool advance_poll(std::uint64_t clocks);
  void tick();

private:
  [[nodiscard]] std::uint32_t host_input() const;

  struct RamPort {
    PruRam &ram;
    std::uint32_t offset;
  };

  [[nodiscard]] std::uint32_t fetch(std::uint16_t word_address) override;
  [[nodiscard]] std::uint32_t constant(unsigned int index) const override;
  void load(std::uint32_t address, std::span<std::uint8_t> bytes) override;
  void store(std::uint32_t address, std::span<const std::uint8_t> bytes) override;
  [[nodiscard]] std::optional<RamPort> local_ram(std::uint32_t address) const;
  [[nodiscard]] std::span<std::byte> system_ram_range(MemoryAccess access) const;

  PruDevices devices_;
  PruSystemRam system_ram_{};
  PruCore core_;
};

}
