// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/dac_serial.hpp"

#include <array>

namespace lead_a1 {

// Provisional converter input profile. The four channels retain wire order.
[[nodiscard]] std::array<float, 4> dac_pcm(const DacSerialFrame &frame) noexcept;

}
