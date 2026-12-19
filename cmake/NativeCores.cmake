# SPDX-License-Identifier: GPL-3.0-only
find_package(Git REQUIRED)
find_package(LLVM 19.1 CONFIG REQUIRED GLOBAL)
if(APPLE)
  include("${CMAKE_CURRENT_LIST_DIR}/LLVM19Darwin.cmake")
endif()
set(manifest "${CMAKE_CURRENT_LIST_DIR}/native-cores.json")
file(READ "${manifest}" lead_a1_native_cores)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${manifest}")

function(lead_a1_add_native_core name)
  string(TOUPPER "${name}" upper_name)
  set(option_name "LEAD_A1_${upper_name}_ROOT")
  set(${option_name} "$ENV{${option_name}}" CACHE PATH "Pinned ${name} source checkout")
  set(root "${${option_name}}")
  if(NOT root)
    set(root "${PROJECT_SOURCE_DIR}/../${name}")
  endif()
  get_filename_component(root "${root}" ABSOLUTE BASE_DIR "${PROJECT_SOURCE_DIR}")
  string(JSON revision GET "${lead_a1_native_cores}" "${name}" revision)
  execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${root}" rev-parse HEAD
    OUTPUT_VARIABLE actual OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE status ERROR_QUIET)
  if(NOT status EQUAL 0 OR NOT actual STREQUAL revision)
    message(FATAL_ERROR "${option_name} must point to ${name} at ${revision} (cmake/native-cores.json)")
  endif()
  execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${root}" status --porcelain --untracked-files=all --
    CMakeLists.txt cmake src include
    OUTPUT_VARIABLE changes OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
  if(NOT changes STREQUAL "")
    message(FATAL_ERROR "${option_name} contains changes to pinned build inputs")
  endif()

  set(BUILD_TESTING OFF)
  add_subdirectory("${root}" "native-${name}" EXCLUDE_FROM_ALL SYSTEM)
  install(FILES "${root}/LICENSE" "${root}/THIRD_PARTY.txt"
    DESTINATION "share/doc/lead-a1-emu/licenses/${name}")
  get_target_property(target "${name}::core" ALIASED_TARGET)
  lead_a1_harden_native(${target})
  if(DEFINED lead_a1_dependency_sanitizers)
    target_compile_options(${target} PRIVATE "-fsanitize=${lead_a1_dependency_sanitizers}"
      -fno-sanitize-recover=all -fno-omit-frame-pointer -g)
  endif()
endfunction()

lead_a1_add_native_core(armv5)
lead_a1_add_native_core(sharc)
