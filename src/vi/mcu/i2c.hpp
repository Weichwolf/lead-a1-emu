// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

struct I2cLines {
  std::optional<bool> scl;
  std::optional<bool> sda;
};

enum class I2cMaster : std::uint8_t { unbound, scheduled };

enum class I2cPhase : std::uint8_t { address, data, stop };

struct I2cTransfer {
  I2cPhase phase;
  std::uint8_t address{};
  std::optional<std::uint8_t> data;
  bool writing{};
  std::uint16_t remaining{};
  std::uint64_t module_cycles{};
};

struct I2cResponse {
  bool accepted{};
  std::optional<std::uint8_t> data;
};

// The board supplies bus levels, device responses and clock boundaries.
class I2c final : public MemoryDevice {
public:
  explicit I2c(I2cLines lines, I2cMaster master = I2cMaster::unbound)
      : lines_(lines), master_(master) {}

  static constexpr std::uint32_t status_offset = 0x08;

  [[nodiscard]] std::optional<I2cTransfer> transfer() const;
  [[nodiscard]] std::optional<std::uint32_t> stable_status() const noexcept;
  [[nodiscard]] std::uint32_t pending_interrupts() const noexcept;
  void complete_transfer(I2cResponse response);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct State {
    std::uint32_t prescaler{};
    std::uint32_t low_divider{};
    std::uint32_t high_divider{};
    std::uint32_t mode{};
    std::uint32_t status{0x410};
    std::uint32_t interrupt_mask{};
    std::uint16_t count{};
    std::uint16_t remaining{};
    std::uint8_t address{};
    std::optional<std::uint8_t> output;
    std::optional<std::uint8_t> input;
    bool address_pending{};
    bool stop_pending{};
  };

  [[nodiscard]] std::optional<std::uint32_t> status(const State &state) const noexcept;
  static void finish_stop(State &state) noexcept;
  [[nodiscard]] static std::uint32_t read_vector(State &state) noexcept;
  void write_mode(State &state, std::uint32_t value);
  I2cLines lines_;
  I2cMaster master_;
  State current_;
  std::optional<State> pending_;
};

}
