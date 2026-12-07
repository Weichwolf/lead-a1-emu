// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/contact_scan_port.hpp"

#include "vi/memory.hpp"

#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace lead_a1 {
namespace {

std::size_t selector_slot(std::uint8_t selector) {
  if (selector == 0) { return 0; }
  if (!std::has_single_bit(selector)) { throw std::runtime_error("Unsupported contact selector"); }
  return static_cast<std::size_t>(std::bit_width(selector));
}

}

void ContactScanPort::sample(std::uint8_t selector, std::optional<std::uint16_t> value) {
  if (in_instruction_) { throw std::logic_error("Contact sample changed during a transaction"); }
  samples_.at(selector_slot(selector)) = value;
}

std::uint64_t ContactScanPort::read(MemoryAccess access) {
  if (access.address != 0 || access.size != sample_bytes) {
    throw std::runtime_error("Unsupported contact port read");
  }
  const auto selector = in_instruction_ ? staged_ : selected_;
  if (!selector) { throw std::runtime_error("Unknown contact selector"); }
  const auto value = samples_.at(selector_slot(*selector));
  if (!value) {
    throw std::runtime_error("Missing raw contact sample for selector " +
                             std::to_string(*selector));
  }
  return *value;
}

void ContactScanPort::write(MemoryAccess access, std::uint64_t value) {
  if (access.address != 0 || access.size != 1 || value > std::numeric_limits<std::uint8_t>::max()) {
    throw std::runtime_error("Unsupported contact port write");
  }
  const auto selector = static_cast<std::uint8_t>(value);
  static_cast<void>(selector_slot(selector));
  (in_instruction_ ? staged_ : selected_) = selector;
}

void ContactScanPort::begin_instruction() {
  if (in_instruction_) { throw std::logic_error("Nested contact port transaction"); }
  staged_ = selected_;
  in_instruction_ = true;
}

void ContactScanPort::commit_instruction() noexcept {
  if (in_instruction_) { selected_ = staged_; }
  in_instruction_ = false;
}

void ContactScanPort::abort_instruction() noexcept {
  in_instruction_ = false;
}

}
