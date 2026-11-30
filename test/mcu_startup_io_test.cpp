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
constexpr std::uint32_t psc_status = 0x01c10128;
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
  require(!io.read(io.owner, psc_status, word_bytes, value), "Missing PSC device accepted a read");
  const auto missing_read = board.fault();
  require(missing_read && missing_read->operation == "read" &&
              missing_read->access.address == psc_status &&
              missing_read->access.size == word_bytes && !missing_read->cause,
          "Missing PSC device did not preserve the failing read");
  require(board.completed() == 3, "Rejected access counted as completed");
}

}

int main() {
  try {
    check_startup_bus();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
