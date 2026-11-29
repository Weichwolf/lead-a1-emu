// SPDX-License-Identifier: GPL-3.0-only
#include "board/panel_scan_port.hpp"
#include "common/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {

constexpr lead_a1::MemoryAccess row{.address = 0, .size = 1};
constexpr lead_a1::MemoryAccess select{.address = 7, .size = 1};
constexpr std::array<std::uint32_t, 3> output_offsets{1, 2, 4};
constexpr std::uint8_t first_inputs = 0x3a;
constexpr std::uint8_t second_inputs = 0xc5;

void require(bool condition, const std::source_location &where = std::source_location::current()) {
  if (!condition) {
    throw std::runtime_error("Panel scan expectation at line " + std::to_string(where.line()));
  }
}

template <typename Error, typename Action>
void rejects(const Action &action, std::string_view diagnostic) {
  try {
    action();
  } catch (const Error &error) {
    require(std::string_view(error.what()).contains(diagnostic));
    return;
  }
  throw std::runtime_error("Panel scan accepted an unsupported operation");
}

void scan_inputs() {
  lead_a1::PanelScanPort port;
  require(!port.latches().input_selector);
  port.sample(1, first_inputs);
  port.sample(2, second_inputs);
  rejects<std::runtime_error>([&] { static_cast<void>(port.read(row)); }, "selector is unknown");
  port.begin_instruction();
  port.write(select, 1);
  require(!port.latches().input_selector);
  rejects<std::logic_error>([&] { port.sample(1, second_inputs); }, "active instruction");
  port.commit_instruction();
  require(port.latches().input_selector == 1 && port.read(row) == first_inputs);

  port.begin_instruction();
  port.write(select, 2);
  require(port.read(row) == second_inputs && port.latches().input_selector == 1);
  port.abort_instruction();
  require(port.read(row) == first_inputs);
  port.sample(1, std::nullopt);
  rejects<std::runtime_error>([&] { static_cast<void>(port.read(row)); }, "sample for selector 1");
  port.write(select, 2);
  require(port.read(row) == second_inputs);
}

void scan_outputs() {
  constexpr std::uint8_t row_mask = 0xfd;
  constexpr std::array<std::uint8_t, 3> bytes{0x13, 0x57, 0xbd};
  lead_a1::PanelScanPort port;
  port.begin_instruction();
  port.write(row, row_mask);
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    port.write({.address = output_offsets[i], .size = 1}, bytes[i]);
    require(!port.latches().output_data[i]);
  }
  require(!port.latches().output_row);
  port.commit_instruction();
  require(port.latches().output_row == row_mask && !port.latches().input_selector);
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    require(port.latches().output_data[i] == bytes[i]);
  }
  rejects<std::runtime_error>([&] { static_cast<void>(port.read(select)); }, "register read");
  rejects<std::runtime_error>([&] { port.write({.address = select.address, .size = 2}, 1); },
                              "write width");
  rejects<std::runtime_error>([&] { port.write({.address = 3, .size = 1}, 0); }, "register write");
}

}

int main() try {
  scan_inputs();
  scan_outputs();
  return 0;
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
