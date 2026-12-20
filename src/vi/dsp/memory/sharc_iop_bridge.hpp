// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/memory/sharc_memory.hpp"
#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct SharcIopIntent {
  std::uint32_t pc{};
  std::uint32_t address{}; // Logical peripheral word address.
  AccessKind operation{AccessKind::read};
  unsigned int delivery_cycles{}; // Explicit4/5 write or7/8 read timing input.
  bool operator==(const SharcIopIntent &) const = default;
};

struct SharcIopWrite {
  SharcIopIntent intent{};
  std::uint32_t value{};
  std::uint64_t posted_at{};
  bool operator==(const SharcIopWrite &) const = default;
};

struct SharcIopRead {
  std::optional<std::uint64_t> started_at{std::nullopt};
  std::optional<std::uint32_t> response{std::nullopt};
  std::uint64_t held_cycles{};
  bool operator==(const SharcIopRead &) const = default;
};

struct SharcIopState {
  std::uint64_t clocks{};
  std::optional<std::uint64_t> last_write{std::nullopt};
  std::optional<std::uint64_t> last_read{std::nullopt};
  // Storage bound, not a claim about the physical FIFO depth.
  std::array<std::optional<SharcIopWrite>, 4> writes{};
  unsigned int write_count{};
  std::optional<SharcIopIntent> request{std::nullopt};
  std::optional<SharcIopRead> read{std::nullopt};
  bool operator==(const SharcIopState &) const = default;
};

// Peripheral control-register bridge, PGR7-7/8. Map this device into core
// memory; the separate peripheral memory maps the real target devices.
// Writes post at CPU retirement and deliver later; reads drain prior writes,
// capture real target data, and retain that response until CPU retirement.
// The owner supplies CCLK ticks and documented per-access latency inputs;
// this does not infer a physical phase, clock a CPU or emulate FIFO hangs.
class SharcIopBridge final : public MemoryDevice {
public:
  SharcIopBridge(SharcMemory &core,
                 SharcMemory &peripheral,
                 SharcIoMapping window,
                 SharcIopState initial = {});
  [[nodiscard]] SharcIopState state() const;
  [[nodiscard]] std::optional<SharcIopIntent> request() const noexcept;
  [[nodiscard]] SharcIopState snapshot() const;
  void issue(SharcIopIntent intent);
  [[nodiscard]] bool ready() const;
  // A genuine request wait; a failed due delivery needs retry_due, not time.
  [[nodiscard]] bool waiting() const;
  [[nodiscard]] bool bound_to(const SharcMemory &core, std::uint32_t address) const;
  [[nodiscard]] std::optional<std::uint64_t> delivery_in() const;
  // Advance through at most the first delivery. Conflicting DMA can defer a
  // read at that timestamp. A failed transfer remains due for retry_due.
  void advance_to_boundary(std::uint64_t elapsed,
                           std::optional<std::uint32_t> busy_read_word = std::nullopt);
  void tick(std::optional<std::uint32_t> busy_read_word = std::nullopt);
  [[nodiscard]] bool can_advance_idle(std::uint64_t clocks) const noexcept;
  [[nodiscard]] bool advance_idle(std::uint64_t clocks) noexcept;
  [[nodiscard]] std::uint64_t quiet_prefix(std::uint64_t limit) const;
  [[nodiscard]] bool advance_before_delivery(std::uint64_t clocks);
  void retry_due();
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  friend class SharcIopPort;
  void idle() const;
  void validate_intent(SharcIopIntent intent) const;
  void validate_state(const SharcIopState &state) const;
  void deliver_due();
  [[nodiscard]] std::uint32_t transfer(SharcIopIntent intent, std::uint32_t value);
  [[nodiscard]] SharcIopState &retirement(MemoryAccess access, AccessKind operation);
  [[nodiscard]] SharcIopState &working();
  [[nodiscard]] const SharcIopState &working() const;
  SharcMemory &core_;
  SharcMemory &peripheral_;
  SharcIoMapping window_;
  SharcIopState current_;
  std::optional<SharcIopState> staged_;
};

// Disjoint core address windows can share the same bridge queue and clock.
// This view translates relative callback offsets only; it has no own timing,
// target data or readiness. Map each view once in the bound core memory.
class SharcIopPort final : public MemoryDevice {
public:
  SharcIopPort(SharcIopBridge &bridge, SharcIoMapping window);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  friend class SharcIopBridge;
  [[nodiscard]] MemoryAccess translate(MemoryAccess access) const;
  SharcIopBridge &bridge_;
  SharcIoMapping window_;
};

}
