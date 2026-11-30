// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/aintc.hpp"
#include "vi/mcu/pll_reset_status.hpp"
#include "vi/memory.hpp"

#include <armv5/memory.hpp>
#include <array>
#include <cstdint>
#include <exception>
#include <optional>
#include <string_view>

namespace lead_a1 {

struct McuIoFault {
  std::string_view operation;
  MemoryAccess access;
  std::exception_ptr cause;
};

class McuStartupIo {
public:
  explicit McuStartupIo(PllResetCause cause);
  [[nodiscard]] armv5::Io callbacks();

  [[nodiscard]] const std::optional<McuIoFault> &fault() const noexcept { return fault_; }

  [[nodiscard]] std::uint64_t completed() const noexcept { return completed_; }

private:
  struct Device {
    std::uint32_t base;
    std::uint32_t size;
    MemoryDevice *registers;
  };

  static bool
  read(void *owner, std::uint32_t address, unsigned int width, std::uint32_t &value) noexcept;
  static bool
  write(void *owner, std::uint32_t address, unsigned int width, std::uint32_t value) noexcept;
  static bool
  swap(void *owner, std::uint32_t address, unsigned int width, std::uint32_t &value) noexcept;
  [[nodiscard]] bool access(MemoryAccess access, bool writing, std::uint32_t &value) noexcept;

  static constexpr std::uint32_t pll_base = 0x01c11000;
  static constexpr std::uint32_t aintc_base = 0xfffee000;
  PllResetStatus pll_;
  Aintc aintc_{Aintc::reset_reference()};
  std::array<Device, 2> devices_{{{.base = pll_base, .size = 0x1000, .registers = &pll_},
                                  {.base = aintc_base, .size = 0x2000, .registers = &aintc_}}};
  std::optional<McuIoFault> fault_;
  std::uint64_t completed_{};
};

}
