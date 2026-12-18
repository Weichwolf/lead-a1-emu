// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace lead_a1 {

class PruControl;

class PruRam final : public MemoryDevice {
public:
  PruRam(const Psc &psc, std::size_t size, const PruControl *instruction_owner = nullptr);

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;
  [[nodiscard]] std::uint32_t fetch_word(std::uint32_t address) const;
  void load(std::uint32_t address, std::span<std::uint8_t> bytes);
  void store(std::uint32_t address, std::span<const std::uint8_t> bytes);

private:
  void require_enabled() const;
  void check_range(std::uint32_t address, std::size_t size) const;
  void check_access(MemoryAccess access) const;

  const Psc &psc_;
  const PruControl *instruction_owner_;
  std::size_t size_;
  Memory memory_;
};

}
