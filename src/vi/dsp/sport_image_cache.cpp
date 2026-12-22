// SPDX-License-Identifier: GPL-3.0-only
#include "vi/dsp/sport_image_cache.hpp"

#include "host/sharc_native.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <tuple>
#include <utility>
#include <vector>

namespace lead_a1 {
namespace {

auto region_fields(const sharc::RegionLayout &region) {
  return std::tie(region.space,
                  region.view,
                  region.first,
                  region.count,
                  region.storage_id,
                  region.byte_offset,
                  region.byte_stride,
                  region.readable,
                  region.writable,
                  region.initialized,
                  region.write_via_io);
}

bool same_variant(const sharc::CodeVariant &lhs, const sharc::CodeVariant &rhs) {
  return lhs.id == rhs.id && lhs.entries == rhs.entries && lhs.deferred_loop == rhs.deferred_loop &&
         lhs.owner_boundaries == rhs.owner_boundaries &&
         lhs.layout.ordinary_regions == rhs.layout.ordinary_regions &&
         lhs.layout.journal_mixed_stores == rhs.layout.journal_mixed_stores &&
         std::ranges::equal(lhs.layout.regions,
                            rhs.layout.regions,
                            std::ranges::equal_to{},
                            region_fields,
                            region_fields) &&
         std::ranges::equal(lhs.interrupt_vectors,
                            rhs.interrupt_vectors,
                            [](const auto &a, const auto &b) {
                              return a.source == b.source && a.vector == b.vector;
                            }) &&
         std::ranges::equal(lhs.spans, rhs.spans, [](const auto &a, const auto &b) {
           return a.address == b.address && a.instruction_set == b.instruction_set &&
                  a.parcels == b.parcels;
         });
}

}

sharc::NativeImage SportImageCache::get(sharc::CodeVariant variant,
                                        std::vector<std::uint32_t> contexts,
                                        const DeclareBoundaries &declare,
                                        bool local_cycle_fences) {
  const auto address = variant.entries.at(0);
  const auto existing = entries_.find(address);
  const bool derived_boundaries = static_cast<bool>(declare);
  if (existing != entries_.end() && existing->second.contexts == contexts &&
      existing->second.derived_boundaries == derived_boundaries &&
      existing->second.local_cycle_fences == local_cycle_fences &&
      same_variant(existing->second.variant, variant)) {
    return existing->second.image;
  }

  sharc::CodeImage code{.variants = {variant}, .transitions = {}};
  if (declare) { declare(code); }
  const bool owner_boundaries = !code.variants.front().owner_boundaries.empty();
  auto image = prepare_sharc(code,
                             {.callbacks = {},
                              .mode1_contexts = contexts,
                              .owner_io_boundaries = owner_boundaries,
                              .local_cycle_fences = local_cycle_fences});
  auto inserted = entries_.insert_or_assign(address,
                                            Entry{.variant = std::move(variant),
                                                  .contexts = std::move(contexts),
                                                  .image = std::move(image),
                                                  .derived_boundaries = derived_boundaries,
                                                  .local_cycle_fences = local_cycle_fences,
                                                  .timed_accesses = {}});
  return inserted.first->second.image;
}

}
