// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "common/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

struct PanelScanLatches {
  std::optional<std::uint8_t> input_selector;
  std::optional<std::uint8_t> output_row;
  std::array<std::optional<std::uint8_t>, 3> output_data;
};

// The MCU-facing CS2 scan registers observed in firmware. The board supplies
// resolved input levels for each selector and consumes the committed outputs.
class PanelScanPort final : public MemoryDevice {
public:
  void sample(std::uint8_t selector, std::optional<std::uint8_t> inputs);

  [[nodiscard]] const PanelScanLatches &latches() const { return current_; }

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  std::array<std::optional<std::uint8_t>, 256> inputs_{};
  PanelScanLatches current_{};
  std::optional<PanelScanLatches> pending_;
};

}
