// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace lead_a1 {

class Cs3CommandPort final : public MemoryDevice {
public:
  static constexpr std::uint32_t port_stride = 4;
  static constexpr std::uint32_t address_span = 2 * port_stride;

  struct Strobe {
    std::uint8_t value;
    unsigned int transport;
  };

  explicit Cs3CommandPort(std::optional<std::uint8_t> idle_byte = {}) : idle_byte_(idle_byte) {}

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

  [[nodiscard]] std::size_t remaining_bytes() const noexcept;
  [[nodiscard]] std::optional<Strobe> next_strobe() const noexcept;
  void complete_byte();

private:
  struct PostedWord {
    std::uint32_t value;
    unsigned int transport;
  };

  // One ARM instruction can write both adjacent ports before it yields.
  std::array<PostedWord, 2> words_{};
  std::size_t head_{};
  std::size_t queued_{};
  unsigned int byte_{};
  bool active_{};
  std::optional<PostedWord> pending_;
  std::optional<std::uint8_t> idle_byte_;
};

}
