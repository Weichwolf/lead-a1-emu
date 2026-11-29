// SPDX-License-Identifier: GPL-3.0-only
#include "arm/peripherals/pll_reset_status.hpp"

#include "common/memory.hpp"

#include <cstdint>
#include <stdexcept>

namespace lead_a1 {
namespace {

constexpr std::uint32_t rstype = 0xe4;
constexpr unsigned int word_bytes = 4;

}

void PllResetStatus::latch(PllResetCause cause) {
  if (active_) { throw std::logic_error("PLLC reset event during an active instruction"); }
  switch (cause) {
    case PllResetCause::power_on:
    case PllResetCause::external_warm:
    case PllResetCause::pll_software: cause_ = cause; break;
    default: throw std::invalid_argument("Invalid PLLC reset cause");
  }
}

std::uint64_t PllResetStatus::read(MemoryAccess access) {
  if (access.address != rstype || access.size != word_bytes) {
    throw std::runtime_error("Unsupported PLLC register read");
  }
  if (!cause_) { throw std::runtime_error("Unknown PLLC RSTYPE reset cause"); }
  return static_cast<std::uint64_t>(*cause_);
}

void PllResetStatus::write(MemoryAccess access, std::uint64_t /*value*/) {
  if (access.address == rstype && access.size == word_bytes) {
    throw std::runtime_error("PLLC RSTYPE is read-only");
  }
  throw std::runtime_error("Unsupported PLLC register write");
}

void PllResetStatus::begin_instruction() {
  if (active_) { throw std::logic_error("Nested PLLC transaction"); }
  active_ = true;
}

void PllResetStatus::commit_instruction() noexcept {
  active_ = false;
}

void PllResetStatus::abort_instruction() noexcept {
  active_ = false;
}

}
