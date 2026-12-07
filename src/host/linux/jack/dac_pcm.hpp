// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "host/linux/jack/endpoint.hpp"
#include "vi/board/dac_serial.hpp"

namespace lead_a1 {

// Provisional converter input profile. The four channels retain wire order.
[[nodiscard]] JackPcmFrame dac_pcm(const DacSerialFrame &frame) noexcept;

}
