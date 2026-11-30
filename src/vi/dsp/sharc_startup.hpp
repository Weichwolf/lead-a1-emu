// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/dsp/peripherals/sharc_clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>

namespace lead_a1 {

class SharcMemory;

class SharcStartup {
public:
  [[nodiscard]] std::uint64_t
  advance(sharc::Core &core, const SharcMemory &memory, unsigned int transport);

private:
  void start(sharc::Core &core, const SharcMemory &memory);
  static bool read(void *owner,
                   sharc::MemorySpace space,
                   sharc::MemoryView view,
                   std::uint32_t address,
                   std::uint64_t &value) noexcept;
  bool write_clock(std::uint64_t value) noexcept;

  static constexpr std::size_t kernel_bytes = 1536;
  std::array<std::byte, kernel_bytes> code_{};
  SharcClock clock_{{.configuration = 0, .input_stable = true, .reset_settled = true}};
  std::exception_ptr device_fault_;
  bool started_{};
  bool clock_access_{};
};

}
