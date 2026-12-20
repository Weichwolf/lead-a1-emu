// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace lead_a1 {

enum class SharcWidth : std::uint8_t {
  short16 = 16,
  normal32 = 32,
  extended40 = 40,
  wide48 = 48,
  long64 = 64
};

struct SharcAccess {
  std::uint32_t address{};
  SharcWidth width{SharcWidth::normal32};
};

struct SharcRegion {
  unsigned int bank{};
  std::uint32_t first_halfword{};
  std::uint32_t halfwords{};
  std::string name;
  bool writable{true};
  bool executable{true};
};

struct SharcIoMapping {
  std::uint32_t first_word{};
  std::uint32_t words{};
};

struct SharcCell {
  std::uint16_t value{};
  std::uint16_t known{};
  bool operator==(const SharcCell &) const = default;
};

struct SharcWordBank {
  std::uint32_t first{};
  std::span<std::uint32_t> words;
  bool writable{};
};

// Logical PM/DM/IOP addresses are words. RAM views share physical 16-bit cells.
class SharcMemory {
public:
  SharcMemory() = default;
  ~SharcMemory();
  SharcMemory(const SharcMemory &) = delete;
  SharcMemory &operator=(const SharcMemory &) = delete;
  SharcMemory(SharcMemory &&) = delete;
  SharcMemory &operator=(SharcMemory &&) = delete;
  void map(SharcRegion region, std::span<const SharcCell> initial = {});
  // Explicit candidate geometry, not physical Nord identification or reset.
  void map_2148x_5mbit_ram();
  // Stable backing for the longest fully initialized normal-word range of each
  // physical mapping. The caller must keep this RAM alive and exclusively owned.
  [[nodiscard]] std::vector<SharcWordBank> initialized_word_banks();
  void map_io(SharcIoMapping mapping, MemoryDevice &device);
  void rebind_io(SharcIoMapping mapping, const MemoryDevice *current, MemoryDevice &replacement);
  [[nodiscard]] std::uint64_t read(SharcAccess access, AccessKind kind = AccessKind::read) const;
  void write(SharcAccess access, std::uint64_t value);

  void set_pc(std::uint32_t pc) { pc_ = pc; }

  [[nodiscard]] std::uint32_t pc() const { return pc_; }

  [[nodiscard]] bool active() const { return active_; }

  void begin_instruction();
  void commit_instruction();
  void abort_instruction() noexcept;

  // The caller retains exclusive ownership of this RAM until publication.
  // Bound the journal in physical halfwords. Storage grows with active writes.
  void begin_ram_window(std::size_t maximum_writes);
  void commit_ram_window();
  void abort_ram_window() noexcept;

private:
  friend class SharcIopBridge;

  struct Region {
    SharcRegion mapping;
    std::vector<std::uint32_t> words;
    std::vector<std::uint32_t> known;

    [[nodiscard]] bool has_word(std::size_t halfword) const;
    [[nodiscard]] SharcCell cell(std::size_t halfword) const;
    void set_cell(std::size_t halfword, SharcCell value);
  };

  struct IoRegion {
    std::uint32_t first_word;
    std::uint32_t words;
    MemoryDevice *device;
    mutable bool joined{};
  };

  struct Write {
    std::size_t region;
    std::size_t cell;
    SharcCell value;
  };

  struct Located {
    std::size_t region;
    std::size_t cell;
  };

  struct WordUndo {
    std::size_t region;
    std::size_t word;
    std::uint32_t value;
    std::uint32_t known;
  };

  struct RamWindow {
    std::size_t maximum_halfwords;
    std::uint32_t pc;
    std::size_t written_halfwords{};
  };

  struct PhysicalCell {
    unsigned int bank;
    std::uint32_t index;
  };

  [[nodiscard]] Located locate(PhysicalCell position) const;
  [[nodiscard]] SharcCell cell(Located location) const;
  [[nodiscard]] const IoRegion *io(SharcAccess access) const;
  void join(const IoRegion &region) const;
  void check_write_capacity(unsigned int halfwords) const;
  void remember_word(Located location, unsigned int halfwords);
  void restore_word(const WordUndo &record) noexcept;
  void write_cell(const Write &entry);
  std::vector<Region> regions_;
  std::vector<IoRegion> io_;
  std::array<WordUndo, 32> packet_undo_{};
  std::vector<WordUndo> undo_;
  std::optional<RamWindow> window_;
  std::size_t packet_entries_{};
  std::size_t packet_halfwords_{};
  std::uint32_t pc_{};
  bool active_{};
  mutable bool io_joined_{};
};

}
