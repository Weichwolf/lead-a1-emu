// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/board_trace.hpp"
#include "vi/board/serial_eeprom.hpp"

#include <cstdint>
#include <optional>
#include <span>

namespace lead_a1 {

class McuStartupIo;
struct PcmOutputFrame;

struct OsHostIo {
  std::uint32_t sample_rate;
  void *owner;
  void (*start)(void *);
  void (*poll)(void *, McuStartupIo &, std::uint64_t);
  void (*frame)(void *, const PcmOutputFrame &) noexcept;
  BoardTrace board_trace{};
  // Asynchronous host input or failure, independent of PCM delivery.
  bool (*pending)(const void *) noexcept {};
};

void run_os(std::span<const char> bundle,
            std::optional<OsHostIo> host = {},
            EepromInput eeprom = {});

}
