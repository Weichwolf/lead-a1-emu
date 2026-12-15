// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <armv5/core.hpp>
#include <armv5/memory.hpp>
#include <array>
#include <sharc/core.hpp>
#include <sharc/memory.hpp>

namespace lead_a1 {

// The board supplies storage and I/O. Each processor has its own state.
// The firmware VM binds each SHARC to its own execution thread.
struct NativeProcessors {
  NativeProcessors(armv5::Memory memory, armv5::Io io, std::array<sharc::Memory, 2> dsp_memory);

  armv5::Core mcu;
  std::array<sharc::Core, 2> dsps;
};

}
