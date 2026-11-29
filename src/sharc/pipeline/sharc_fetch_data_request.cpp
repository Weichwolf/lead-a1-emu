// SPDX-License-Identifier: GPL-3.0-only
#include "common/memory.hpp"
#include "sharc/core/sharc.hpp"
#include "sharc/core/sharc_dag_internal.hpp"
#include "sharc/core/sharc_internal.hpp"
#include "sharc/memory/sharc_memory.hpp"
#include "sharc/peripherals/sharc_control.hpp"
#include "sharc/pipeline/sharc_fetch.hpp"
#include "sharc/pipeline/sharc_fetch_internal.hpp"

#include <cstdint>
#include <exception>
#include <ios>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace lead_a1 {
namespace {

bool internal_operation(std::uint64_t opcode) {
  constexpr std::uint64_t register_mask = 0xf00000000000;
  constexpr std::uint64_t register_move = 0x700000000000;
  if ((opcode & register_mask) == register_move) { return true; }
  constexpr unsigned int class_shift = 40;
  constexpr unsigned int system_bit = 20;
  constexpr unsigned int cache_stack = 23;
  switch (opcode >> class_shift) {
    case 0:
    case 1:
    case 2:
    case 6:
    case 7:
    case 10:
    case 11:
    case 12:
    case 13:
    case 14:
    case 15:
    case system_bit:
    case cache_stack: return true;
    default: return false;
  }
}

SharcWidth direct_width(const SharcControl *control, SharcAccess access, unsigned int reg) {
  const auto address = access.address;
  constexpr unsigned int px = 0x6b;
  constexpr std::uint32_t normal_begin = 0x80000;
  constexpr std::uint32_t normal_end = 0x100000;
  if (reg == px) {
    if (address < normal_begin || address >= normal_end) {
      throw std::runtime_error("SHARC PX data request outside normal-word RAM not qualified");
    }
    return SharcWidth::wide48;
  }
  if (!detail::sharc_data_ureg(reg)) {
    throw std::runtime_error("SHARC RAM non-data UREG request not qualified");
  }
  constexpr std::uint32_t short_end = 0x200000;
  if (address >= normal_end && address < short_end) { return SharcWidth::short16; }
  if (control == nullptr) {
    throw std::runtime_error("SHARC RAM data request requires its SYSCTL width reference");
  }
  static_cast<void>(control->snapshot());
  return control->data_width(address);
}

void scalar(const SharcState &state) {
  const auto mode = state.effective[detail::sharc_mode1];
  if ((mode.known & detail::sharc_simd) == 0 || (mode.value & detail::sharc_simd) != 0) {
    throw std::runtime_error("SHARC SIMD data RAM requests not qualified");
  }
}

std::optional<SharcFetchDataAccess>
direct_operand(const SharcState &state, const SharcFetchWord &word, const SharcControl *control) {
  constexpr unsigned int class_shift = 40;
  constexpr unsigned int first_direct = 16;
  constexpr unsigned int last_direct = 19;
  const auto type = word.opcode >> class_shift;
  if (type < first_direct || type > last_direct) {
    if (internal_operation(word.opcode)) { return {}; }
    throw std::runtime_error("SHARC data RAM request encoding not qualified");
  }
  constexpr std::uint64_t long_word = std::uint64_t{1} << 39;
  if ((word.opcode & long_word) != 0) {
    throw std::runtime_error("SHARC forced-LW data RAM request not qualified");
  }
  constexpr std::uint32_t iop_end = 0x40000;
  const auto address = static_cast<std::uint32_t>(word.opcode);
  if (address < iop_end) { return {}; }
  scalar(state);
  constexpr unsigned int register_mask = 127;
  const auto reg = static_cast<unsigned int>((word.opcode >> 32) & register_mask);
  constexpr unsigned int first_program = 18;
  return SharcFetchDataAccess{
      .pc = word.address,
      .access = {.address = address, .width = direct_width(control, {.address = address}, reg)},
      .operation = (type & 1) != 0 ? AccessKind::write : AccessKind::read,
      .program = type >= first_program};
}

std::optional<SharcFetchDataAccess>
operand(const SharcState &state, const SharcFetchWord &word, const SharcControl *control) {
  SharcFetchDataAccess request{.pc = word.address, .access = {}};
  if (const auto instruction = detail::sharc_dag_instruction(word.opcode)) {
    if (!instruction->qualified || !word.dag) {
      throw std::runtime_error("SHARC data request requires its qualified captured DAG address");
    }
    scalar(state);
    detail::sharc_validate_dag_address(word.opcode, *word.dag);
    if (control != nullptr) { static_cast<void>(control->snapshot()); }
    const auto width = detail::sharc_dag_width(control, word.dag->address, *instruction);
    if (width != word.dag->width) {
      throw std::runtime_error("SHARC data request DAG width changed before Execute");
    }
    request.access = {.address = word.dag->address, .width = width};
    request.operation = instruction->write ? AccessKind::write : AccessKind::read;
    request.program = instruction->program;
  } else {
    const auto direct = direct_operand(state, word, control);
    if (!direct) { return {}; }
    request = *direct;
  }
  // Core40 stores drive a real48-bit memory operation with the pad byte.
  if (request.operation == AccessKind::write && request.access.width == SharcWidth::extended40) {
    request.access.width = SharcWidth::wide48;
  }
  if (word.pm_data && *word.pm_data != request.program) {
    throw std::runtime_error("SHARC data RAM PM request changed before Execute");
  }
  return request;
}

}

std::optional<SharcFetchDataAccess> SharcFetch::data_ram_request(const Sharc &cpu) const try {
  if (&cpu.memory_ != &memory_ || memory_.active() || state_.execute) {
    throw std::logic_error("SHARC data request requires its idle bound core and retired Execute");
  }
  if (cpu.state_.idle_pc ||
      (cpu.state_.spi_boot && cpu.state_.spi_boot != SharcSpiBootPhase::interrupt)) {
    return {};
  }
  if (state_.flow) { detail::sharc_fetch_flow_guard(cpu.state_, state_); }
  if (!state_.address) { return {}; }
  return operand(cpu.state_, *state_.address, cpu.control_);
} catch (const std::exception &error) {

  std::ostringstream message;
  message << "SHARC data RAM request pc=0x" << std::hex << cpu.state_.pc
          << " operation=preview Address=";
  if (state_.address) {
    message << "0x" << state_.address->address << " opcode=0x" << state_.address->opcode;
    if (state_.address->dag) {
      message << " word-address=0x" << state_.address->dag->address;
    } else {
      constexpr unsigned int first_direct = 16;
      constexpr unsigned int last_direct = 19;
      constexpr unsigned int class_shift = 40;
      const auto type = state_.address->opcode >> class_shift;
      if (type >= first_direct && type <= last_direct) {
        message << " word-address=0x" << static_cast<std::uint32_t>(state_.address->opcode);
      }
    }
  } else {
    message << "absent";
  }
  message << ": " << error.what();
  throw std::runtime_error(message.str());
}

}
