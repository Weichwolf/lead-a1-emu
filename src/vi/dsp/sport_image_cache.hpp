// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <sharc/core.hpp>
#include <vector>

namespace lead_a1 {

// Owned by one DSP with a fixed SRAM mapping and firmware I/O map.
class SportImageCache {
public:
  using DeclareBoundaries = std::function<void(sharc::CodeImage &)>;

  // The declaration depends on the fetched code and the owner's fixed I/O map.
  [[nodiscard]] sharc::NativeImage get(sharc::CodeVariant variant,
                                       std::vector<std::uint32_t> contexts,
                                       const DeclareBoundaries &declare = {},
                                       bool local_cycle_fences = false);

private:
  friend class SharcStartup;

  struct Binding {
    unsigned transport;
    std::optional<std::uint32_t> body_end;
    std::uint32_t mode;
    std::uint32_t effective;
    std::uint32_t known;
    bool operator==(const Binding &) const = default;
  };

  struct Entry {
    sharc::CodeVariant variant;
    std::vector<std::uint32_t> contexts;
    sharc::NativeImage image;
    bool derived_boundaries{}, local_cycle_fences{};
    std::optional<Binding> binding = std::nullopt;
    std::vector<sharc::AbsoluteDataAccess> timed_accesses;
  };

  std::map<std::uint32_t, Entry> entries_;
};

}
