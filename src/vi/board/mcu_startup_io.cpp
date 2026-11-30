// SPDX-License-Identifier: GPL-3.0-only
#include "vi/board/mcu_startup_io.hpp"

#include "vi/mcu/pll_reset_status.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <armv5/memory.hpp>
#include <cstdint>
#include <exception>
#include <string_view>

namespace lead_a1 {

McuStartupIo::McuStartupIo(PllResetCause cause) {
  pll_.latch(cause);
}

armv5::Io McuStartupIo::callbacks() {
  return {.owner = this, .read = read, .write = write, .swap = swap};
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
