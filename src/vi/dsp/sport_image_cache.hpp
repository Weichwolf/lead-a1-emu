// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <sharc/core.hpp>
#include <vector>

namespace lead_a1 {

// Owned by a single DSP. The caller supplies a fresh fetch and layout at each section entry.
class SportImageCache {
public:
  using DeclareBoundaries = std::function<void(sharc::CodeImage &)>;

  // The declaration depends on the fetched code and the owner's fixed I/O map.
  [[nodiscard]] sharc::NativeImage get(sharc::CodeVariant variant,
                                       std::vector<std::uint32_t> contexts,
                                       const DeclareBoundaries &declare = {});

private:
  struct Entry {
    sharc::CodeVariant variant;
    std::vector<std::uint32_t> contexts;
    sharc::NativeImage image;
    bool derived_boundaries{};
  };

  std::map<std::uint32_t, Entry> entries_;
};

}
