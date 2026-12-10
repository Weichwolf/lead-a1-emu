// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <cstdlib>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

namespace lead_a1::detail {

inline void release_compiler_heap() noexcept {
#if defined(__GLIBC__)
  // Released LLVM allocations can leave resident pages in glibc's arenas.
  static_cast<void>(malloc_trim(0));
#endif
}

}
