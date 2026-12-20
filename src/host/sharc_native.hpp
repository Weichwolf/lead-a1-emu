// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdint>
#include <sharc/core.hpp>

namespace lead_a1 {

[[nodiscard]] sharc::NativeImage prepare_sharc(const sharc::CodeImage &code,
                                               const sharc::CompileOptions &options);
[[nodiscard]] std::uint64_t sharc_native_objects_built() noexcept;

}
