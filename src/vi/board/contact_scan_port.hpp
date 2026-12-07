// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace lead_a1 {

class ContactScanPort final : public MemoryDevice {
public:
  static constexpr std::uint32_t base = 0x62004000;
  static constexpr unsigned int sample_bytes = 2;

  void sample(std::uint8_t selector, std::optional<std::uint16_t> value);
  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  // Zero is the initial selector used before the first one-hot scan write.
  std::array<std::optional<std::uint16_t>, 9> samples_{};
  std::optional<std::uint8_t> selected_;
  std::optional<std::uint8_t> staged_;
  bool in_instruction_{};
};

}
