// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

class PruBus {
public:
  virtual ~PruBus() = default;
  [[nodiscard]] virtual std::uint32_t fetch(std::uint16_t word_address) = 0;
  [[nodiscard]] virtual std::uint32_t constant(unsigned int index) const = 0;
  virtual void load(std::uint32_t address, std::span<std::uint8_t> bytes) = 0;
  virtual void store(std::uint32_t address, std::span<const std::uint8_t> bytes) = 0;
};

struct PruState {
  std::array<std::uint32_t, 32> registers{};
  std::uint16_t pc{};
  bool halted{};
};

// Addresses are byte-addressed on the data bus and word-addressed on fetch.
// The owner supplies the sampled R31 input for each instruction.
class PruCore final {
public:
  void reset() noexcept;

  void resume() noexcept { state_.halted = false; }

  void step(PruBus &bus, std::uint32_t input);
  [[nodiscard]] bool step_registers(PruBus &bus, std::uint32_t input);
  // Inspect only immutable instruction memory. The owner holds R31 input
  // constant and ends the interval before any observer or producer runs.
  [[nodiscard]] bool polling(PruBus &bus, std::uint32_t input) const;

  struct PollWindow {
    std::uint32_t input;
    std::uint64_t clocks;
  };

  [[nodiscard]] bool advance_poll(PruBus &bus, PollWindow window);

  [[nodiscard]] const PruState &state() const noexcept { return state_; }

private:
  struct RegisterWrite {
    unsigned int operand;
    std::uint32_t value;
  };

  [[nodiscard]] std::uint32_t read_register(unsigned int operand) const;
  void write_register(RegisterWrite write);
  [[nodiscard]] std::uint32_t right_operand(std::uint32_t instruction) const;
  [[nodiscard]] std::uint16_t sequential_pc() const noexcept;
  [[nodiscard]] std::optional<std::uint16_t> poll_successor(PruBus &bus) const;
  [[nodiscard]] std::optional<std::uint16_t> poll_alternate(PruBus &bus, std::uint32_t input) const;
  [[nodiscard]] std::uint16_t jump_target(std::uint32_t instruction) const;
  [[nodiscard]] std::uint16_t execute_control(std::uint32_t instruction);
  [[nodiscard]] std::uint16_t execute_branch(std::uint32_t instruction) const;
  void execute(PruBus &bus, std::uint32_t instruction);
  void transfer(PruBus &bus, std::uint32_t instruction);

  PruState state_;
  std::uint32_t input_{};
};

}
