// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/mcu/psc.hpp"
#include "vi/memory.hpp"

#include <cstddef>
#include <cstdint>

namespace lead_a1 {

class PruRam final : public MemoryDevice {
public:
  PruRam(const Psc &psc, std::size_t size);

  [[nodiscard]] std::uint64_t read(MemoryAccess access) override;
  void write(MemoryAccess access, std::uint64_t value) override;
  void begin_instruction() override;
  void commit_instruction() noexcept override;
  void abort_instruction() noexcept override;

private:
  void check_access(MemoryAccess access) const;

  const Psc &psc_;
  Memory memory_;
};

}
