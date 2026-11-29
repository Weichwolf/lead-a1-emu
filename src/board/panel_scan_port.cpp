// SPDX-License-Identifier: GPL-3.0-only
#include "board/panel_scan_port.hpp"

#include "common/memory.hpp"

#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace lead_a1 {
namespace {

constexpr std::uint32_t scan_row = 0;
constexpr std::uint32_t data0 = 1;
constexpr std::uint32_t data1 = 2;
constexpr std::uint32_t data2 = 4;
constexpr std::uint32_t selector_register = 7;

}

void PanelScanPort::sample(std::uint8_t selector, std::optional<std::uint8_t> inputs) {
  if (pending_) { throw std::logic_error("Panel input changed during an active instruction"); }
  inputs_[selector] = inputs;
}

std::uint64_t PanelScanPort::read(MemoryAccess access) {
  if (access.size != 1 || access.address != scan_row) {
    throw std::runtime_error("Unsupported panel scan register read");
  }
  const auto &state = pending_ ? *pending_ : current_;
  const auto selected = state.input_selector;
  if (!selected) { throw std::runtime_error("Panel input selector is unknown"); }
  const auto value = inputs_[*selected];
  if (!value) {
    throw std::runtime_error("Missing panel input sample for selector " +
                             std::to_string(*selected));
  }
  return *value;
}

void PanelScanPort::write(MemoryAccess access, std::uint64_t value) {
  if (access.size != 1 || value > std::numeric_limits<std::uint8_t>::max()) {
    throw std::runtime_error("Unsupported panel scan register write width or value");
  }
  auto &state = pending_ ? *pending_ : current_;
  const auto byte = static_cast<std::uint8_t>(value);
  switch (access.address) {
    case scan_row: state.output_row = byte; break;
    case data0: state.output_data[0] = byte; break;
    case data1: state.output_data[1] = byte; break;
    case data2: state.output_data[2] = byte; break;
    case selector_register: state.input_selector = byte; break;
    default: throw std::runtime_error("Unsupported panel scan register write");
  }
}

void PanelScanPort::begin_instruction() {
  if (pending_) { throw std::logic_error("Nested panel scan transaction"); }
  pending_ = current_;
}

void PanelScanPort::commit_instruction() noexcept {
  if (pending_) { current_ = *pending_; }
  pending_.reset();
}

void PanelScanPort::abort_instruction() noexcept {
  pending_.reset();
}

}
