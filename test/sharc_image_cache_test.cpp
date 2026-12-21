// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sport_image_cache.hpp"

#include <cstdint>
#include <exception>
#include <iostream>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <stdexcept>
#include <vector>

namespace {

sharc::CodeVariant program(bool write_via_io) {
  constexpr std::uint32_t entry = 0x100;
  constexpr std::uint32_t ram = 0x80000;
  constexpr unsigned int instruction_bytes = 6;
  constexpr std::uint16_t absolute_dm_store_r0 = 0x1100;
  constexpr std::uint16_t ram_address_high = 0x0008;
  // Classic absolute DM R0 store to 0x80000 followed by NOP.
  sharc::CodeVariant variant;
  variant.spans.emplace_back(
      entry,
      sharc::InstructionSet::isa,
      std::vector<std::uint16_t>{absolute_dm_store_r0, ram_address_high, 0, 0, 0, 0});
  variant.entries.push_back(entry);
  variant.layout.ordinary_regions = true;
  variant.layout.regions = {{.space = sharc::MemorySpace::program,
                             .view = sharc::MemoryView::instruction,
                             .first = entry,
                             .count = 2,
                             .byte_stride = instruction_bytes,
                             .writable = false,
                             .initialized = true},
                            {.first = ram,
                             .count = 1,
                             .storage_id = 1,
                             .byte_stride = sizeof(std::uint32_t),
                             .initialized = true,
                             .write_via_io = write_via_io}};
  return variant;
}

void check_write_route() {
  lead_a1::SportImageCache cache;
  const auto direct_code = program(false);
  const auto owned_code = program(true);
  const auto direct = cache.get(direct_code, {0});
  auto mixed_code = direct_code;
  mixed_code.layout.journal_mixed_stores = true;
  const auto mixed = cache.get(mixed_code, {0});
  if (mixed.report().identity == direct.report().identity) {
    throw std::runtime_error("The SHARC cache ignored the mixed packet store policy");
  }
  const auto owned = cache.get(owned_code, {0});
  const sharc::CompileOptions options{.callbacks = {},
                                      .mode1_contexts = std::vector<std::uint32_t>{0}};
  const auto direct_identity =
      sharc::Core::lower({.variants = {direct_code}, .transitions = {}}, options);
  const auto owned_identity =
      sharc::Core::lower({.variants = {owned_code}, .transitions = {}}, options);
  if (direct.report().identity != direct_identity.identity() ||
      owned.report().identity != owned_identity.identity() ||
      direct_identity.identity() == owned_identity.identity()) {
    throw std::runtime_error("The SHARC cache reused direct RAM stores for owner-routed writes");
  }

  if (cache.get(direct_code, {0}).report().identity != direct_identity.identity()) {
    throw std::runtime_error("The SHARC cache reused owner-routed writes for direct RAM stores");
  }
}

void check_reuses_boundaries() {
  lead_a1::SportImageCache cache;
  const auto code = program(true);
  unsigned int declarations{};
  const auto declare = [&declarations](sharc::CodeImage &image) {
    ++declarations;
    image.variants.front().owner_boundaries = {image.variants.front().entries.front()};
  };
  const auto plain = cache.get(code, {0});
  const auto initial = cache.get(code, {0}, declare);
  const auto repeated = cache.get(code, {0}, declare);
  auto expected = code;
  expected.owner_boundaries = {code.entries.front()};
  const auto identity = sharc::Core::lower({.variants = {expected}, .transitions = {}},
                                           {.callbacks = {},
                                            .mode1_contexts = std::vector<std::uint32_t>{0},
                                            .owner_io_boundaries = true});
  if (declarations != 1 || plain.report().identity == identity.identity() ||
      initial.report().identity != identity.identity() ||
      repeated.report().identity != identity.identity()) {
    throw std::runtime_error("The same SPORT inputs did not reuse the prepared owner boundaries");
  }
}

}

int main() try {
  check_write_route();
  check_reuses_boundaries();
} catch (const std::exception &error) {

  std::cerr << error.what() << '\n';
  return 1;
}
