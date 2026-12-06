// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <sharc/core.hpp>
#include <vector>

namespace lead_a1 {

[[nodiscard]] sharc::NativeImage prepare_sharc(const sharc::CodeImage &code,
                                               const std::vector<std::uint32_t> &mode1_contexts);

}
