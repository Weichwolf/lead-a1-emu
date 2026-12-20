// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include "vi/board/serial_eeprom.hpp"

#include <span>

namespace lead_a1 {

void run_coreaudio_os(std::span<const char> bundle, EepromInput eeprom);

}
