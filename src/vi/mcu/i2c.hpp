// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <cstdint>
#include <optional>

namespace lead_a1 {

struct I2cLines {
  std::optional<bool> scl;
  std::optional<bool> sda;
};

// Controller configuration and idle bus interface from SPRUH93D section 22.3.
class I2c final : public MemoryDevice {
public:
  explicit I2c(I2cLines lines) : lines_(lines) {}

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  struct State {
    std::uint32_t prescaler{};
    std::uint32_t low_divider{};
    std::uint32_t high_divider{};
    std::uint32_t mode{};
    std::uint32_t status{0x410};
  };

  I2cLines lines_;
  State current_;
  std::optional<State> pending_;
};

}
