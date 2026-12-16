// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <armv5/core.hpp>

namespace lead_a1 {

[[nodiscard]] armv5::NativeImage
prepare_arm(const armv5::CodeImage &image,
            armv5::CompileOptions::DoublewordAlignment alignment =
                armv5::CompileOptions::DoublewordAlignment::doubleword);

}
