// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/board_trace.hpp"
#include "vi/board/serial_eeprom.hpp"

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
  BoardTrace board_trace{};
  bool group_sharc_application{true};
};

void run_os(std::span<const char> bundle,
            std::optional<OsHostIo> host = {},
            EepromInput eeprom = {});

}
