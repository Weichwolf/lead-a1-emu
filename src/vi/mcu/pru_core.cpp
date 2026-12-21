// SPDX-License-Identifier: GPL-3.0-only
#include "vi/mcu/pru_core.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>

namespace lead_a1 {
namespace {

// PRU instruction field layout, SPRUIJ2 and the AM18x PRU instruction set.
constexpr unsigned int format_shift = 29;
constexpr unsigned int operation_shift = 25;
constexpr unsigned int comparison_shift = 27;
constexpr unsigned int load_bit = 28;
constexpr unsigned int immediate_bit = 24;
constexpr unsigned int right_shift = 16;
constexpr unsigned int left_shift = 8;
constexpr unsigned int selector_shift = 5;
constexpr unsigned int index_mask = 31;
constexpr unsigned int byte_mask = 0xff;
constexpr unsigned int word_bits = 32;
constexpr unsigned int bits_per_byte = 8;
constexpr unsigned int bytes_per_register = 4;
constexpr unsigned int output_register = 30;
constexpr unsigned int input_register = 31;
constexpr unsigned int maximum_burst = 124;

constexpr std::uint32_t field(std::uint32_t word, unsigned int shift, unsigned int mask) {
  return (word >> shift) & mask;
}

constexpr bool bit(std::uint32_t word, unsigned int index) {
  return field(word, index, 1) != 0;
}

struct RegisterField {
  std::uint32_t mask;
  unsigned int shift;
};

RegisterField register_field(unsigned int operand) {
  constexpr std::array widths{
      RegisterField{.mask = 0xff, .shift = 0},
      RegisterField{.mask = 0xff, .shift = 8},
      RegisterField{.mask = 0xff, .shift = 16},
      RegisterField{.mask = 0xff, .shift = 24},
      RegisterField{.mask = 0xffff, .shift = 0},
      RegisterField{.mask = 0xffff, .shift = 8},
      RegisterField{.mask = 0xffff, .shift = 16},
      RegisterField{.mask = std::numeric_limits<std::uint32_t>::max(), .shift = 0},
  };
  return widths[(operand >> selector_shift) & 7];
}

constexpr auto width_limit = std::uint64_t{1} << word_bits;

std::uint32_t wrapping_add(std::uint32_t left, std::uint64_t right) {
  return static_cast<std::uint32_t>(left + right);
}

std::uint32_t wrapping_subtract(std::uint32_t left, std::uint64_t right) {
  return static_cast<std::uint32_t>((width_limit + left) - right);
}

struct AluOperands {
  std::uint32_t left;
  std::uint32_t right;
};

std::uint32_t alu(unsigned int operation, AluOperands operands) {
  const auto [left, right] = operands;
  switch (operation) {
    case 0: return wrapping_add(left, right);
    case 2: return wrapping_subtract(left, right);
    case 4: return static_cast<std::uint32_t>(std::uint64_t{left} << (right & index_mask));
    case 5: return left >> (right & index_mask);
    case 6: return wrapping_subtract(right, left);
    case 8: return left & right;
    case 9: return left | right;
    case 10: return left ^ right;
    case 11: return ~left;
    case 12: return std::min(left, right);
    case 13: return std::max(left, right);
    case 14: return left & ~(std::uint32_t{1} << (right & index_mask));
    case 15: return left | (std::uint32_t{1} << (right & index_mask));
    default: throw std::runtime_error("Unsupported PRU arithmetic operation");
  }
}

int branch_offset(std::uint32_t instruction) {
  constexpr unsigned int offset_sign = 0x200;
  const auto raw =
      (field(instruction, operation_shift, 3) << bits_per_byte) | field(instruction, 0, byte_mask);
  return static_cast<int>(raw ^ offset_sign) - static_cast<int>(offset_sign);
}

}

void PruCore::reset() noexcept {
  state_ = {};
}

std::uint32_t PruCore::read_register(unsigned int operand) const {
  const auto index = operand & index_mask;
  const auto [mask, shift] = register_field(operand);
  const auto value = index == input_register ? input_ : state_.registers[index];
  return (value >> shift) & mask;
}

void PruCore::write_register(RegisterWrite write) {
  const auto [operand, value] = write;
  const auto index = operand & index_mask;
  const auto [mask, shift] = register_field(operand);
  const auto bits = (value & mask) << shift;
  if (index == input_register) {
    constexpr unsigned int signal_enable = 1U << 5;
    if ((bits & signal_enable) != 0) {
      throw std::runtime_error("Unsupported PRU R31 system event output");
    }
    return;
  }
  auto &reg = state_.registers[index];
  reg = (reg & ~(mask << shift)) | bits;
}

std::uint32_t PruCore::right_operand(std::uint32_t instruction) const {
  const auto operand = field(instruction, right_shift, byte_mask);
  return bit(instruction, immediate_bit) ? operand : read_register(operand);
}

std::uint16_t PruCore::sequential_pc() const noexcept {
  return static_cast<std::uint16_t>(state_.pc + 1U);
}

std::optional<std::uint16_t> PruCore::poll_successor(PruBus &bus) const {
  const auto instruction = bus.fetch(state_.pc);
  switch (field(instruction, format_shift, 7)) {
    case 1:
      if (field(instruction, operation_shift, 0xf) == 0) { return jump_target(instruction); }
      return {};
    case 2:
    case 3:
    case 6: return execute_branch(instruction);
    default: return {};
  }
}

std::optional<std::uint16_t> PruCore::poll_alternate(PruBus &bus, std::uint32_t input) const {
  if (state_.halted) { return {}; }
  auto probe = *this;
  probe.input_ = input;
  const auto next = probe.poll_successor(bus);
  if (!next || *next == state_.pc) { return next; }
  probe.state_.pc = *next;
  return probe.poll_successor(bus) == state_.pc ? next : std::nullopt;
}

bool PruCore::polling(PruBus &bus, std::uint32_t input) const {
  return poll_alternate(bus, input).has_value();
}

bool PruCore::advance_poll(PruBus &bus, PollWindow window) {
  const auto [input, clocks] = window;
  const auto next = poll_alternate(bus, input);
  if (!next) { return false; }
  if (clocks != 0) {
    input_ = input;
    if ((clocks & 1U) != 0) { state_.pc = *next; }
  }
  return true;
}

std::uint16_t PruCore::jump_target(std::uint32_t instruction) const {
  constexpr unsigned int immediate_word_mask = 0xffff;
  const auto target = bit(instruction, immediate_bit)
                          ? field(instruction, left_shift, immediate_word_mask)
                          : right_operand(instruction);
  return static_cast<std::uint16_t>(target);
}

std::uint16_t PruCore::execute_control(std::uint32_t instruction) {
  constexpr unsigned int immediate_word_mask = 0xffff;
  const auto operation = field(instruction, operation_shift, 0xf);
  const auto destination = field(instruction, 0, byte_mask);
  const auto immediate = field(instruction, left_shift, immediate_word_mask);
  switch (operation) {
    case 0: return jump_target(instruction);
    case 2: write_register({.operand = destination, .value = immediate}); break;
    case 3: {
      const auto operand = field(instruction, left_shift, byte_mask);
      const auto value = read_register(operand);
      const auto pattern = bit(right_operand(instruction), 0) ? value : ~value;
      const auto matched =
          static_cast<unsigned int>(std::bit_width(pattern & register_field(operand).mask));
      write_register({.operand = destination, .value = matched == 0 ? word_bits : matched - 1});
      break;
    }
    case 5: state_.halted = true; return state_.pc;
    default: throw std::runtime_error("Unsupported PRU control operation");
  }
  return sequential_pc();
}

std::uint16_t PruCore::execute_branch(std::uint32_t instruction) const {
  const auto next = sequential_pc();
  const auto target =
      static_cast<std::uint16_t>(static_cast<int>(state_.pc) + branch_offset(instruction));
  const auto left = read_register(field(instruction, left_shift, byte_mask));
  const auto right = right_operand(instruction);
  if (field(instruction, format_shift, 7) == 6) {
    const auto condition = field(instruction, comparison_shift, 3);
    if (condition != 1 && condition != 2) {
      throw std::runtime_error("Unsupported PRU bit-test condition");
    }
    const bool set = bit(left, right & index_mask);
    return set == (condition == 2) ? target : next;
  }
  const auto condition = field(instruction, comparison_shift, 7);
  unsigned int comparison = 2;
  if (right < left) { comparison = 1; }
  if (right > left) { comparison = 4; }
  if (condition == 0) { throw std::runtime_error("Unsupported PRU comparison"); }
  return (condition & comparison) != 0 ? target : next;
}

void PruCore::transfer(PruBus &bus, std::uint32_t instruction) {
  constexpr unsigned int burst_middle_shift = 13;
  constexpr unsigned int burst_low_shift = 7;
  const auto encoded = (field(instruction, operation_shift, 7) << 4) |
                       (field(instruction, burst_middle_shift, 7) << 1) |
                       field(instruction, burst_low_shift, 1);
  const auto count =
      encoded < maximum_burst
          ? encoded + 1
          : field(state_.registers[0], (encoded - maximum_burst) * bits_per_byte, byte_mask);
  const auto first = (field(instruction, 0, index_mask) * bytes_per_register) +
                     field(instruction, selector_shift, 3);
  constexpr unsigned int register_bytes = output_register * bytes_per_register;
  if (count == 0 || first >= register_bytes || count > register_bytes - first) {
    throw std::runtime_error("Unsupported PRU transfer register range");
  }
  const auto base = field(instruction, left_shift, index_mask);
  const bool indexed_constant = field(instruction, format_shift, 7) == 4;
  const auto address = wrapping_add(indexed_constant ? bus.constant(base) : state_.registers[base],
                                    right_operand(instruction));
  std::array<std::uint8_t, register_bytes> buffer{};
  const auto bytes = std::span(buffer).first(count);
  const bool load = bit(instruction, load_bit);
  if (load) { bus.load(address, bytes); }
  for (unsigned int i = 0; i < count; ++i) {
    const auto position = first + i;
    const auto index = position / bytes_per_register;
    const auto selector = (position % bytes_per_register) << selector_shift;
    if (load) {
      write_register({.operand = index | selector, .value = bytes[i]});
    } else {
      bytes[i] = static_cast<std::uint8_t>(read_register(index | selector));
    }
  }
  if (!load) { bus.store(address, bytes); }
}

void PruCore::step(PruBus &bus, std::uint32_t input) {
  if (state_.halted) { return; }
  input_ = input;
  execute(bus, bus.fetch(state_.pc));
}

bool PruCore::step_registers(PruBus &bus, std::uint32_t input) {
  if (state_.halted) { return false; }
  const auto instruction = bus.fetch(state_.pc);
  const auto format = field(instruction, format_shift, 7);
  constexpr unsigned int halt_operation = 5;
  if (format == 4 || format == 7 ||
      (format == 1 && field(instruction, operation_shift, 0xf) == halt_operation)) {
    return false;
  }
  input_ = input;
  execute(bus, instruction);
  return true;
}

void PruCore::execute(PruBus &bus, std::uint32_t instruction) {
  auto next = sequential_pc();
  switch (field(instruction, format_shift, 7)) {
    case 0: {
      const auto left = read_register(field(instruction, left_shift, byte_mask));
      const auto value = alu(field(instruction, operation_shift, 0xf),
                             {.left = left, .right = right_operand(instruction)});
      write_register({.operand = field(instruction, 0, byte_mask), .value = value});
      break;
    }
    case 1: next = execute_control(instruction); break;
    case 2:
    case 3:
    case 6: next = execute_branch(instruction); break;
    case 4:
    case 7: transfer(bus, instruction); break;
    default: throw std::runtime_error("Unsupported PRU instruction format");
  }
  state_.pc = next;
}

}
