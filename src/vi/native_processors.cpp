// SPDX-License-Identifier: GPL-3.0-only
#include "vi/native_processors.hpp"

#include <armv5/memory.hpp>
#include <array>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>
#include <utility>

namespace lead_a1 {

NativeProcessors::NativeProcessors(armv5::Memory memory,
                                   armv5::Io io,
                                   std::array<sharc::Memory, 2> dsp_memory)
    : mcu(memory, io),
      dsps{sharc::Core(std::move(dsp_memory[0])), sharc::Core(std::move(dsp_memory[1]))} {}

}
