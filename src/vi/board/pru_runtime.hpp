// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/pru_core.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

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

  void reset() noexcept;
  [[nodiscard]] std::optional<std::uint16_t> running_pc(std::uint64_t through) const noexcept;

  [[nodiscard]] bool needs_clock() const noexcept;
  [[nodiscard]] std::optional<std::uint64_t> next_publication(std::uint64_t first);

  [[nodiscard]] bool parked() const noexcept { return poll_.has_value(); }

  void settle(std::uint64_t through);

  void invalidate() noexcept;

  [[nodiscard]] std::optional<std::uint64_t> publish_input(std::uint64_t through);
  [[nodiscard]] bool execute_publication(std::uint64_t timestamp);

private:
  [[nodiscard]] std::uint32_t host_input() const;
  [[nodiscard]] bool park_poll(std::uint64_t first);
  void settle_poll(std::uint64_t through);
  void settle_registers(std::uint64_t through);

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

  struct Poll {
    std::uint64_t first;
    std::uint32_t input;
    std::uint16_t alternate;
  };

  PruDevices devices_;
  PruSystemRam system_ram_{};
  PruCore core_;
  std::optional<Poll> poll_;
  PruCore predicted_;
  std::vector<std::uint16_t> register_pcs_;
  std::uint64_t register_first_{};
  std::size_t register_settled_{};
  std::uint32_t register_input_{};
};

}
