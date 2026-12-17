// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <armv5/core.hpp>

namespace lead_a1 {

[[nodiscard]] armv5::NativeImage prepare_arm(const armv5::CodeImage &image,
                                             const armv5::CompileOptions &options = {});

}
