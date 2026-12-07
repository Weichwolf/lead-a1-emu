// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

class McuStartupIo;
struct DacSerialFrame;

struct OsHostIo {
  std::uint32_t sample_rate;
  void *owner;
  void (*start)(void *);
  void (*poll)(void *, McuStartupIo &, std::uint64_t);
  void (*frame)(void *, const DacSerialFrame &) noexcept;
};

void run_os(std::span<const char> bundle,
            std::optional<OsHostIo> host = {},
            std::span<const std::byte> eeprom = {});

}
