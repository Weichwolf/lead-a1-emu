// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/pcm_output.hpp"

#include <array>

namespace lead_a1 {

// Provisional converter input profile. The four channels retain wire order.
[[nodiscard]] std::array<float, 4> dac_pcm(const PcmOutputFrame &frame) noexcept;

}
