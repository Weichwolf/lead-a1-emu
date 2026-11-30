// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"

#include "vi/mcu/pll_reset_status.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/memory.hpp>
#include <cstdint>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace lead_a1 {

McuStartupIo::McuStartupIo(PllResetCause cause) {
  pll_.latch(cause);
}

armv5::Io McuStartupIo::callbacks() {
  return {.owner = this, .read = read, .write = write, .swap = swap};
}

std::optional<std::uint64_t> McuStartupIo::next_event_cycle() const {
  const auto event = scheduler_.next();
  return event ? std::optional{event->timestamp} : std::nullopt;
}

void McuStartupIo::arm_boundary(std::uint64_t cycles) {
  if (const auto next = scheduler_.next()) {
    if (next->timestamp <= cycles) {
      const auto dispatch = scheduler_.claim();
      if (!dispatch) { throw std::logic_error("PSC completion disappeared"); }
      psc_.complete_transition();
      const auto pru = psc_.pru_state();
      if (!pru) { throw std::logic_error("PSC0 lacks its PRU module"); }
      pruss_.set_module_state(*pru);
      scheduler_.retire(dispatch->event);
      scheduler_.complete(dispatch->event, std::nullopt);
    }
  } else if (psc_.transitioning()) {
    // The VM startup profile uses a one-base-cycle PSC delay after retirement
    // of the command write. Deliver completion at the next ARM boundary.
    scheduler_.rearm(0, cycles + 1);
  }
}

bool McuStartupIo::read(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t &value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, false, value);
}

bool McuStartupIo::write(void *owner,
                         std::uint32_t address,
                         unsigned int width,
                         std::uint32_t value) noexcept {
  return static_cast<McuStartupIo *>(owner)->access(
      {.address = address, .size = width}, true, value);
}

bool McuStartupIo::swap(void *owner,
                        std::uint32_t address,
                        unsigned int width,
                        std::uint32_t & /*value*/) noexcept {
  static_cast<McuStartupIo *>(owner)->fault_ =
      McuIoFault{.operation = "swap", .access = {.address = address, .size = width}, .cause = {}};
  return false;
}

bool McuStartupIo::access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept {
  fault_.reset();
  const std::string_view operation = writing ? "write" : "read";
  auto *const device = std::ranges::find_if(devices_, [access](const Device &mapping) {
    return access.address >= mapping.base && access.address - mapping.base < mapping.size &&
           access.size <= mapping.size - (access.address - mapping.base);
  });
  if (device == devices_.end()) {
    fault_ = McuIoFault{.operation = operation, .access = access, .cause = {}};
    return false;
  }
  auto &registers = *device->registers;
  const MemoryAccess offset{.address = access.address - device->base, .size = access.size};
  try {
    // The core delivers each completed ARM bus access in program order.
    registers.begin_instruction();
    try {
      if (writing) {
        registers.write(offset, value);
        if (&registers == &psc_ && mcu_ != nullptr) { mcu_->request_yield(); }
      } else {
        value = static_cast<std::uint32_t>(registers.read(offset));
      }
    } catch (...) {
      registers.abort_instruction();
      throw;
    }
    registers.commit_instruction();
    ++completed_;
    return true;
  } catch (...) {
    fault_ =
        McuIoFault{.operation = operation, .access = access, .cause = std::current_exception()};
    return false;
  }
}

}
