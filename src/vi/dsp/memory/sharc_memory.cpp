// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/memory/sharc_memory.hpp"

#include "vi/dsp/memory/sharc_memory_view.hpp"
#include "vi/memory.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <ios>
#include <limits>
#include <ranges>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

constexpr std::uint32_t long_base = 0x40000;
constexpr std::uint32_t bank_cells = 0x40000;
constexpr unsigned int half_bits = 16;
constexpr auto half_mask = std::uint32_t{0xffff};
constexpr auto word_mask = std::numeric_limits<std::uint32_t>::max();

unsigned int width_bits(SharcWidth width) {
  switch (width) {
    case SharcWidth::short16:
    case SharcWidth::normal32:
    case SharcWidth::extended40:
    case SharcWidth::wide48:
    case SharcWidth::long64: return static_cast<unsigned int>(width);
    default: throw std::invalid_argument("Invalid SHARC word width");
  }
}

std::string
context(std::uint32_t pc, SharcAccess access, AccessKind kind, const std::string &reason) {
  std::ostringstream text;
  const char *operation = "read";
  if (kind == AccessKind::write) { operation = "write"; }
  if (kind == AccessKind::fetch) { operation = "fetch"; }
  text << "SHARC memory " << operation << " pc=0x" << std::hex << pc << " word-address=0x"
       << access.address << std::dec << " bits=" << static_cast<unsigned int>(access.width) << ": "
       << reason;
  return text.str();
}

std::uint64_t mask(SharcWidth width) {
  const auto bits = width_bits(width);
  return width == SharcWidth::long64 ? std::numeric_limits<std::uint64_t>::max()
                                     : (std::uint64_t{1} << bits) - 1;
}

}

bool SharcMemory::Region::has_word(std::size_t halfword) const {
  return halfword % 2 == 0 && halfword + 1 < mapping.halfwords;
}

SharcCell SharcMemory::Region::cell(std::size_t halfword) const {
  const auto shift = (halfword % 2) * half_bits;
  const auto index = halfword / 2;
  return {.value = static_cast<std::uint16_t>(words[index] >> shift),
          .known = static_cast<std::uint16_t>(known[index] >> shift)};
}

void SharcMemory::Region::set_cell(std::size_t halfword, SharcCell value) {
  const auto shift = (halfword % 2) * half_bits;
  const auto index = halfword / 2;
  const auto mask = half_mask << shift;
  words[index] = (words[index] & ~mask) | (std::uint32_t{value.value} << shift);
  known[index] = (known[index] & ~mask) | (std::uint32_t{value.known} << shift);
}

SharcMemory::~SharcMemory() {
  abort_instruction();
}

void SharcMemory::map(SharcRegion region, std::span<const SharcCell> initial) {
  if (active_ || region.bank >= 4 || region.halfwords == 0 || region.first_halfword >= bank_cells ||
      region.halfwords > bank_cells - region.first_halfword || initial.size() > region.halfwords) {
    throw std::invalid_argument("Invalid SHARC physical mapping");
  }
  for (const auto &entry : regions_) {
    const auto &other = entry.mapping;
    if (other.bank == region.bank &&
        region.first_halfword < other.first_halfword + other.halfwords &&
        other.first_halfword < region.first_halfword + region.halfwords) {
      throw std::invalid_argument("Overlapping SHARC physical mapping");
    }
  }
  for (const auto &cell : initial) {
    if ((cell.value & ~cell.known) != 0) {
      throw std::invalid_argument("Invalid SHARC cell knowledge");
    }
  }
  const auto words = (std::size_t{region.halfwords} + 1) / 2;
  Region entry{.mapping = std::move(region),
               .words = std::vector<std::uint32_t>(words),
               .known = std::vector<std::uint32_t>(words)};
  for (std::size_t halfword = 0; halfword < initial.size(); ++halfword) {
    entry.set_cell(halfword, initial[halfword]);
  }
  regions_.push_back(std::move(entry));
}

void SharcMemory::map_2148x_5mbit_ram() {
  constexpr std::uint32_t upper_ram = 0x24000;
  constexpr std::uint32_t large_cells = 0x18000;
  constexpr std::uint32_t small_cells = 0x10000;
  if (active_ || !regions_.empty()) {
    throw std::logic_error("SHARC geometry needs an empty memory");
  }
  for (unsigned int bank = 0; bank < 4; ++bank) {
    map({.bank = bank,
         .first_halfword = bank < 2 ? upper_ram : 0,
         .halfwords = bank < 2 ? large_cells : small_cells,
         .name = "candidate 5-Mbit SRAM bank " + std::to_string(bank)});
  }
}

std::vector<SharcWordBank> SharcMemory::initialized_word_banks() {
  if (active_) { throw std::logic_error("SHARC word bank binding during a memory transaction"); }
  std::vector<SharcWordBank> banks;
  for (auto &region : regions_) {
    const auto &mapping = region.mapping;
    if (mapping.first_halfword % 2 != 0) { continue; }
    std::size_t best_first = 0;
    std::size_t best_count = 0;
    std::size_t first = 0;
    for (std::size_t word = 0; word < mapping.halfwords / 2; ++word) {
      if (region.known[word] != word_mask) {
        first = word + 1;
        continue;
      }
      const auto count = word - first + 1;
      if (count > best_count) {
        best_first = first;
        best_count = count;
      }
    }
    if (best_count == 0) { continue; }
    banks.push_back({.first = sharc_normal_ram_first + (mapping.bank * sharc_normal_bank_words) +
                              (mapping.first_halfword / 2) + static_cast<std::uint32_t>(best_first),
                     .words = std::span(region.words).subspan(best_first, best_count),
                     .writable = mapping.writable});
  }
  return banks;
}

void SharcMemory::map_io(SharcIoMapping mapping, MemoryDevice &device) {
  const auto [first_word, words] = mapping;
  if (active_ || words == 0 || first_word >= long_base || words > long_base - first_word) {
    throw std::invalid_argument("Invalid SHARC IOP mapping");
  }
  for (const auto &entry : io_) {
    if (entry.device == &device ||
        (first_word < entry.first_word + entry.words && entry.first_word < first_word + words)) {
      throw std::invalid_argument("Overlapping or repeated SHARC IOP mapping");
    }
  }
  io_.push_back({.first_word = first_word, .words = words, .device = &device, .joined = false});
}

void SharcMemory::rebind_io(SharcIoMapping mapping,
                            const MemoryDevice *current,
                            MemoryDevice &replacement) {
  if (active_) { throw std::logic_error("SHARC IOP rebind during active instruction"); }
  const auto slot = std::ranges::find_if(io_, [&](const auto &entry) {
    return entry.first_word == mapping.first_word && entry.words == mapping.words &&
           entry.device == current;
  });
  if (slot == io_.end()) { throw std::invalid_argument("Missing previous SHARC IOP mapping"); }
  if (std::ranges::any_of(io_, [&](const auto &entry) { return entry.device == &replacement; })) {
    throw std::invalid_argument("Repeated replacement SHARC IOP device");
  }
  slot->device = &replacement;
}

const SharcMemory::IoRegion *SharcMemory::io(SharcAccess access) const {
  if (access.address >= long_base) { return nullptr; }
  if (access.width != SharcWidth::normal32) {
    throw std::runtime_error("SHARC IOP requires 32-bit words");
  }
  const auto found = std::ranges::find_if(io_, [access](const auto &entry) {
    return access.address >= entry.first_word && access.address - entry.first_word < entry.words;
  });
  if (found == io_.end()) { throw std::runtime_error("Unmapped SHARC IOP register"); }
  return &*found;
}

void SharcMemory::join(const IoRegion &region) const {
  if (active_ && !region.joined) {
    region.device->begin_instruction();
    region.joined = true;
    io_joined_ = true;
  }
}

SharcMemory::Located SharcMemory::locate(PhysicalCell position) const {
  const auto [bank, index] = position;
  // The firmware maps one contiguous region per bank in bank order.
  // Additional or split mappings retain the physical-cell lookup.
  if (bank < regions_.size()) {
    const auto &region = regions_[bank].mapping;
    if (region.bank == bank && index >= region.first_halfword &&
        index - region.first_halfword < region.halfwords) {
      return {.region = bank, .cell = index - region.first_halfword};
    }
  }
  for (std::size_t entry = 0; entry < regions_.size(); ++entry) {
    const auto &region = regions_[entry].mapping;
    if (region.bank == bank && index >= region.first_halfword &&
        index - region.first_halfword < region.halfwords) {
      return {.region = entry, .cell = index - region.first_halfword};
    }
  }
  throw std::runtime_error("Unmapped SHARC physical RAM/ROM cell");
}

SharcCell SharcMemory::cell(Located location) const {
  return regions_[location.region].cell(location.cell);
}

void SharcMemory::fetch_visa(std::uint32_t first, std::span<std::uint16_t> parcels) const {
  SharcAccess access{.address = first, .width = SharcWidth::short16};
  try {
    while (!parcels.empty()) {
      const auto view = sharc_memory_view(access);
      const auto location = locate({.bank = view.bank, .index = view.cell});
      const auto &region = regions_[location.region];
      if (!region.mapping.executable) {
        throw std::runtime_error("Non-executable SHARC physical region");
      }
      const auto count =
          std::min<std::size_t>(parcels.size(), region.mapping.halfwords - location.cell);
      // Each little-endian word holds two consecutive VISA parcels. A
      // partially known end word needs the exact halfword check below.
      if constexpr (std::endian::native == std::endian::little) {
        const auto first_word = location.cell / 2;
        const auto past_word = (location.cell + count + 1) / 2;
        const auto known = std::span(region.known).subspan(first_word, past_word - first_word);
        if (std::ranges::all_of(known, [](auto bits) { return bits == word_mask; })) {
          const auto source =
              std::as_bytes(std::span(region.words))
                  .subspan(location.cell * sizeof(std::uint16_t), count * sizeof(std::uint16_t));
          std::ranges::copy(source, std::as_writable_bytes(parcels).begin());
          access.address += static_cast<std::uint32_t>(count);
          parcels = parcels.subspan(count);
          continue;
        }
      }
      for (std::size_t index = 0; index < count; ++index) {
        const auto part = region.cell(location.cell + index);
        if (part.known != half_mask) { throw std::runtime_error("Unknown SHARC memory bits"); }
        parcels[index] = part.value;
        ++access.address;
      }
      parcels = parcels.subspan(count);
    }
  } catch (const std::exception &error) {
    throw std::runtime_error(context(pc_, access, AccessKind::fetch, error.what()));
  }
}

std::uint64_t SharcMemory::read(SharcAccess access, AccessKind kind) const try {
  static_cast<void>(width_bits(access.width));
  if (kind != AccessKind::read && kind != AccessKind::fetch) {
    throw std::invalid_argument("Invalid SHARC read kind");
  }
  if (const auto *entry = io(access)) {
    if (kind == AccessKind::fetch) { throw std::runtime_error("SHARC instruction fetch from IOP"); }
    join(*entry);
    const auto value =
        entry->device->read({.address = (access.address - entry->first_word) * 4, .size = 4});
    if (value > word_mask) { throw std::runtime_error("Oversized SHARC IOP readback"); }
    return value;
  }
  const auto view = sharc_memory_view(access);
  if (access.width == SharcWidth::normal32) {
    const auto location = locate({.bank = view.bank, .index = view.cell});
    const auto &region = regions_[location.region];
    if (region.has_word(location.cell)) {
      if (kind == AccessKind::fetch && !region.mapping.executable) {
        throw std::runtime_error("Non-executable SHARC physical region");
      }
      const auto word = location.cell / 2;
      if (region.known[word] != word_mask) {
        throw std::runtime_error("Unknown SHARC memory bits");
      }
      return region.words[word];
    }
  }
  const auto required = mask(access.width) << view.shift;
  std::uint64_t value{};
  for (unsigned int index = 0; index < view.cells; ++index) {
    const auto location = locate({.bank = view.bank, .index = view.cell + index});
    if (kind == AccessKind::fetch && !regions_[location.region].mapping.executable) {
      throw std::runtime_error("Non-executable SHARC physical region");
    }
    const auto part = cell(location);
    const auto needed = static_cast<std::uint16_t>(required >> (index * half_bits));
    if ((needed & ~part.known) != 0) { throw std::runtime_error("Unknown SHARC memory bits"); }
    value |= static_cast<std::uint64_t>(part.value) << (index * half_bits);
  }
  return (value >> view.shift) & mask(access.width);
} catch (const std::exception &error) {

  throw std::runtime_error(context(pc_, access, kind, error.what()));
}

void SharcMemory::write(SharcAccess access, std::uint64_t value) try {
  const auto access_mask = mask(access.width);
  if ((value & ~access_mask) != 0) { throw std::runtime_error("Oversized SHARC word value"); }
  if (const auto *entry = io(access)) {
    join(*entry);
    entry->device->write({.address = (access.address - entry->first_word) * 4, .size = 4}, value);
    return;
  }
  const auto view = sharc_memory_view(access);
  check_write_capacity(view.cells);
  if (access.width == SharcWidth::normal32) {
    const auto location = locate({.bank = view.bank, .index = view.cell});
    auto &region = regions_[location.region];
    if (region.has_word(location.cell)) {
      if (!region.mapping.writable) { throw std::runtime_error("Read-only SHARC region"); }
      const auto word = location.cell / 2;
      remember_word(location, view.cells);
      region.words[word] = static_cast<std::uint32_t>(value);
      region.known[word] = word_mask;
      return;
    }
  }
  std::array<Write, 4> next{};
  const auto bits = value << view.shift;
  const auto selected = access_mask << view.shift;
  for (unsigned int index = 0; index < view.cells; ++index) {
    const auto location = locate({.bank = view.bank, .index = view.cell + index});
    if (!regions_[location.region].mapping.writable) {
      throw std::runtime_error("Read-only SHARC region");
    }
    const auto written = static_cast<std::uint16_t>(selected >> (index * half_bits));
    const auto fragment = static_cast<std::uint16_t>(bits >> (index * half_bits));
    SharcCell part{.value = fragment, .known = written};
    if (written != std::numeric_limits<std::uint16_t>::max()) {
      const auto old = cell(location);
      part.value = static_cast<std::uint16_t>((old.value & ~written) | (fragment & written));
      part.known |= old.known;
    }
    next[index] = {.region = location.region, .cell = location.cell, .value = part};
  }
  for (unsigned int index = 0; index < view.cells; ++index) { write_cell(next[index]); }
} catch (const std::exception &error) {

  throw std::runtime_error(context(pc_, access, AccessKind::write, error.what()));
}

void SharcMemory::begin_instruction() {
  if (active_) { throw std::logic_error("Nested SHARC memory transaction"); }
  active_ = true;
}

void SharcMemory::commit_instruction() {
  if (!active_) { throw std::logic_error("Missing SHARC memory transaction"); }
  if (io_joined_) {
    for (auto &entry : io_) {
      if (entry.joined) {
        entry.device->commit_instruction();
        entry.joined = false;
      }
    }
    io_joined_ = false;
  }
  packet_entries_ = 0;
  packet_halfwords_ = 0;
  active_ = false;
}

void SharcMemory::abort_instruction() noexcept {
  if (!active_) { return; }
  for (const auto &entry : std::span(packet_undo_).first(packet_entries_) | std::views::reverse) {
    restore_word(entry);
  }
  if (io_joined_) {
    for (auto &entry : io_) {
      if (entry.joined) {
        entry.device->abort_instruction();
        entry.joined = false;
      }
    }
    io_joined_ = false;
  }
  packet_entries_ = 0;
  packet_halfwords_ = 0;
  active_ = false;
}

void SharcMemory::check_write_capacity(unsigned int halfwords) const {
  if (active_ && halfwords > packet_undo_.size() - packet_halfwords_) {
    throw std::runtime_error("SHARC instruction write journal full");
  }
}

void SharcMemory::remember_word(Located location, unsigned int halfwords) {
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

void SharcMemory::restore_word(const WordUndo &record) noexcept {
  auto &region = regions_[record.region];
  region.words[record.word] = record.value;
  region.known[record.word] = record.known;
}

void SharcMemory::write_cell(const Write &entry) {
  remember_word({.region = entry.region, .cell = entry.cell}, 1);
  // Native reads and callback reads observe the same ordered packet effects.
  // The owner retains the bank through instruction retirement.
  regions_[entry.region].set_cell(entry.cell, entry.value);
}

}
