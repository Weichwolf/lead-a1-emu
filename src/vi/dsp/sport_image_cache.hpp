// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <map>
#include <sharc/core.hpp>
#include <vector>

namespace lead_a1 {

// Owned by a single DSP. The caller supplies a fresh fetch and layout at each section entry.
class SportImageCache {
public:
  [[nodiscard]] sharc::NativeImage get(sharc::CodeVariant variant,
                                       std::vector<std::uint32_t> contexts);

private:
  struct Entry {
    sharc::CodeVariant variant;
    std::vector<std::uint32_t> contexts;
    sharc::NativeImage image;
  };

  std::map<std::uint32_t, Entry> entries_;
};

}
