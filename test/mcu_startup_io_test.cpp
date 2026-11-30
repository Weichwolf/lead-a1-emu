// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"
#include "vi/mcu/pll_reset_status.hpp"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {

constexpr std::uint32_t rstype = 0x01c110e4;
constexpr std::uint32_t aintc_control = 0xfffee004;
constexpr std::uint32_t gpio_clear = 0x01e2606c;
constexpr unsigned int word_bytes = 4;

void require(bool condition, const char *message) {
  if (!condition) { throw std::runtime_error(message); }
}

void check_startup_bus() {
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.read(io.owner, rstype, word_bytes, value) && value == 1, "Lost power-on status");
  require(io.write(io.owner, aintc_control, word_bytes, 4), "Lost AINTC control write");
  require(!io.write(io.owner, aintc_control, word_bytes, 1), "Reserved AINTC bits accepted");
  const auto denied_write = board.fault();
  require(denied_write && denied_write->operation == "write" && denied_write->cause,
          "Reserved AINTC control bits did not preserve the device error");
  require(io.read(io.owner, aintc_control, word_bytes, value) && value == 4 && !board.fault(),
          "Rejected write changed AINTC state");
  require(!io.read(io.owner, gpio_clear, word_bytes, value), "Missing GPIO accepted a read");
  const auto missing_read = board.fault();
  require(missing_read && missing_read->operation == "read" &&
              missing_read->access.address == gpio_clear &&
              missing_read->access.size == word_bytes && !missing_read->cause,
          "Missing GPIO did not preserve the failing read");
  require(board.completed() == 3, "Rejected access counted as completed");
}

void check_psc_transition() {
  constexpr std::uint32_t psc_command = 0x01c10120;
  constexpr std::uint32_t psc_status = 0x01c10128;
  constexpr std::uint32_t pru_control = 0x01c10a34;
  constexpr std::uint32_t pru_status = 0x01c10834;
  constexpr std::uint32_t pru_global_enable = 0x01c34010;
  constexpr std::uint32_t enabled_status = 0x1f03;
  constexpr std::uint64_t command_retirement = 100;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(!io.read(io.owner, pru_global_enable, word_bytes, value), "PRUSS was not reset gated");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 0, "PSC reset busy");
  require(io.write(io.owner, pru_control, word_bytes, 3) &&
              io.write(io.owner, psc_command, word_bytes, 1),
          "PSC transition command rejected");
  board.arm_boundary(command_retirement);
  require(board.next_event_cycle() == command_retirement + 1, "Wrong PSC completion deadline");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 1, "PSC busy state lost");
  require(!io.read(io.owner, pru_global_enable, word_bytes, value), "PRUSS enabled too early");
  board.arm_boundary(command_retirement + 1);
  require(!board.next_event_cycle(), "PSC completion remained queued");
  require(io.read(io.owner, psc_status, word_bytes, value) && value == 0, "PSC remained busy");
  require(io.read(io.owner, pru_status, word_bytes, value) && value == enabled_status,
          "PSC did not apply the requested module state");
  require(io.read(io.owner, pru_global_enable, word_bytes, value) && value == 0,
          "PRUSS did not expose its reset value after enable");
}

void check_separate_timer_registers() {
  constexpr std::uint32_t timer0_period34 = 0x01c2001c;
  constexpr std::uint32_t timer1_period34 = 0x01c2101c;
  constexpr std::uint32_t timer0_period = 1000;
  constexpr std::uint32_t timer1_period = 24'000'000;
  lead_a1::McuStartupIo board(lead_a1::PllResetCause::power_on);
  const auto io = board.callbacks();
  std::uint32_t value = 0;
  require(io.write(io.owner, timer0_period34, word_bytes, timer0_period) &&
              io.write(io.owner, timer1_period34, word_bytes, timer1_period),
          "Timer period programming failed");
  require(io.read(io.owner, timer0_period34, word_bytes, value) && value == timer0_period &&
              io.read(io.owner, timer1_period34, word_bytes, value) && value == timer1_period,
          "The two timer instances share register state");
}

}

int main() {
  try {
    check_startup_bus();
    check_psc_transition();
    check_separate_timer_registers();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
