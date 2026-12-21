// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/memory.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace lead_a1 {

inline constexpr std::uint32_t sharc_normal_ram_first = 0x80000;
inline constexpr std::uint32_t sharc_normal_bank_words = 0x20000;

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
  void fetch_visa(std::uint32_t first, std::span<std::uint16_t> parcels) const;
  [[nodiscard]] std::uint64_t read(SharcAccess access, AccessKind kind = AccessKind::read) const;

  void write(SharcAccess access, std::uint64_t value) {
    // The production banks use one contiguous region per bank in bank order.
    // Split mappings and rejected accesses use the full view and fault path.
    constexpr auto banks = 4U;
    if (access.width == SharcWidth::normal32 && access.address >= sharc_normal_ram_first &&
        value <= std::numeric_limits<std::uint32_t>::max() &&
        packet_halfwords_ <= packet_undo_.size() - 2) {
      const auto offset = access.address - sharc_normal_ram_first;
      const auto bank = offset / sharc_normal_bank_words;
      if (bank < banks && bank < regions_.size()) {
        const auto &region = regions_[bank];
        const auto &mapping = region.mapping;
        const auto cell = 2 * (offset % sharc_normal_bank_words);
        if (mapping.bank == bank && mapping.writable && cell >= mapping.first_halfword &&
            region.has_word(cell - mapping.first_halfword)) {
          store_word({.region = bank, .cell = cell - mapping.first_halfword},
                     static_cast<std::uint32_t>(value));
          return;
        }
      }
    }
    write_mapped(access, value);
  }

  // Retire one native instruction and open its successor. The
  // caller supplies the first transaction when entering from a loader effect.
  void next_packet(std::uint32_t pc) {
    if (!active_ || io_joined_) { commit_instruction(); }
    packet_entries_ = 0;
    packet_halfwords_ = 0;
    active_ = true;
    pc_ = pc;
  }

  void set_pc(std::uint32_t pc) { pc_ = pc; }

  [[nodiscard]] std::uint32_t pc() const { return pc_; }

  [[nodiscard]] bool active() const { return active_; }

  void begin_instruction();
  void commit_instruction();
  void abort_instruction() noexcept;

  // The caller retains exclusive ownership of this RAM until publication.
  // Bound the journal in physical halfwords. Storage grows with active writes.

private:
  friend class SharcIopBridge;

  struct Region {
    SharcRegion mapping;
    std::vector<std::uint32_t> words;
    std::vector<std::uint32_t> known;

    [[nodiscard]] bool has_word(std::size_t halfword) const {
      return halfword % 2 == 0 && halfword + 1 < mapping.halfwords;
    }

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

  struct PhysicalCell {
    unsigned int bank;
    std::uint32_t index;
  };

  [[nodiscard]] Located locate(PhysicalCell position) const;
  [[nodiscard]] SharcCell cell(Located location) const;
  [[nodiscard]] const IoRegion *io(SharcAccess access) const;
  void join(const IoRegion &region) const;
  void check_write_capacity(unsigned int halfwords) const;
  void write_mapped(SharcAccess access, std::uint64_t value);

  void remember_word(Located location, unsigned int halfwords) {
    if (!active_) { return; }
    const auto &region = regions_[location.region];
    const auto word = location.cell / 2;
    const WordUndo previous{.region = location.region,
                            .word = word,
                            .value = region.words[word],
                            .known = region.known[word]};
    packet_undo_[packet_entries_++] = previous;
    packet_halfwords_ += halfwords;
  }

  void store_word(Located location, std::uint32_t value) {
    remember_word(location, 2);
    auto &region = regions_[location.region];
    region.words[location.cell / 2] = value;
    region.known[location.cell / 2] = std::numeric_limits<std::uint32_t>::max();
  }

  void restore_word(const WordUndo &record) noexcept;
  void write_cell(const Write &entry);
  std::vector<Region> regions_;
  std::vector<IoRegion> io_;
  std::array<WordUndo, 32> packet_undo_{};
  std::size_t packet_entries_{};
  std::size_t packet_halfwords_{};
  std::uint32_t pc_{};
  bool active_{};
  mutable bool io_joined_{};
};

}
