# SPDX-License-Identifier: GPL-3.0-only
# Backport LLVM's C++23 aligned-buffer fix to the build-local LLVM 19 headers.
# https://github.com/llvm/llvm-project/commit/6a5dd04013a1442ed4c5861216c8c67a81f37ed0
find_file(llvm19_alignof llvm/Support/AlignOf.h PATHS ${LLVM_INCLUDE_DIRS}
  NO_DEFAULT_PATH REQUIRED NO_CACHE)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${llvm19_alignof}")
file(READ "${llvm19_alignof}" alignof_header)
if(alignof_header MATCHES "using AlignedUnion = std::aligned_union_t")
  string(REPLACE "#include <type_traits>" "#include <algorithm>" alignof_header "${alignof_header}")
  string(REPLACE
    "  using AlignedUnion = std::aligned_union_t<1, T, Ts...>;\n  alignas(alignof(AlignedUnion)) char buffer[sizeof(AlignedUnion)];"
    "  static constexpr std::size_t Align = std::max({alignof(T), alignof(Ts)...});\n  alignas(Align) char buffer[std::max({sizeof(T), sizeof(Ts)...})];"
    alignof_header "${alignof_header}")
  if(alignof_header MATCHES "using AlignedUnion = std::aligned_union_t")
    message(FATAL_ERROR "Unrecognized LLVM 19 AlignOf.h implementation")
  endif()
  set(llvm19_headers "${CMAKE_CURRENT_BINARY_DIR}/generated/llvm19")
  file(CONFIGURE OUTPUT "${llvm19_headers}/llvm/Support/AlignOf.h" CONTENT "${alignof_header}" @ONLY)
  include_directories(BEFORE "${llvm19_headers}")
endif()
