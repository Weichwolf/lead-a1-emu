// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>

namespace lead_a1 {

enum class BoardTraceKind : std::uint8_t {
  flag = 1,
  boot_dma = 2,
  application_dma = 3,
  sport_pad = 4,
  uart_receive = 5,
  dac_delivery = 6,
  finish = 7
};

struct BoardTraceEvent {
  std::uint64_t tick;
  std::uint64_t value;
  std::uint32_t address;
  BoardTraceKind kind;
  std::uint8_t transport{};
  std::uint8_t width{};
  std::uint8_t phase{};
  bool operator==(const BoardTraceEvent &) const = default;
};

// The board publishes committed events on its owning thread.
struct BoardTrace {
  void *owner{};
  void (*observe)(void *, const BoardTraceEvent &) noexcept {};

  void emit(const BoardTraceEvent &event) const noexcept {
    if (observe != nullptr) { observe(owner, event); }
  }
};

}
