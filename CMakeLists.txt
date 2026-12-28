# SPDX-License-Identifier: GPL-3.0-only
cmake_minimum_required(VERSION 3.25)
project(lead_a1_emu VERSION 0.1.0 LANGUAGES C CXX)

include(CTest)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
foreach(language C CXX)
  if(NOT CMAKE_${language}_COMPILER_ID STREQUAL "Clang" OR
     NOT CMAKE_${language}_COMPILER_VERSION VERSION_GREATER_EQUAL 19 OR
     NOT CMAKE_${language}_COMPILER_VERSION VERSION_LESS 20)
    message(FATAL_ERROR "Use LLVM 19: cmake --preset strict")
  endif()
endforeach()
include(cmake/Quality.cmake)
if(APPLE)
  get_filename_component(lead_a1_llvm_bin "${CMAKE_CXX_COMPILER}" DIRECTORY)
  find_program(LEAD_A1_CLANG_TIDY NAMES clang-tidy-19 clang-tidy
    PATHS "${lead_a1_llvm_bin}" NO_DEFAULT_PATH REQUIRED)
  find_program(LEAD_A1_CLANG_FORMAT NAMES clang-format-19 clang-format
    PATHS "${lead_a1_llvm_bin}" NO_DEFAULT_PATH REQUIRED)
  find_program(LEAD_A1_LLVM_NM NAMES llvm-nm-19 llvm-nm
    PATHS "${lead_a1_llvm_bin}" NO_DEFAULT_PATH REQUIRED)
  find_program(LEAD_A1_LLVM_OBJDUMP NAMES llvm-objdump-19 llvm-objdump
    PATHS "${lead_a1_llvm_bin}" NO_DEFAULT_PATH REQUIRED)
  set(lead_a1_native_inspector --objdump "${LEAD_A1_LLVM_OBJDUMP}")
else()
  find_program(LEAD_A1_CLANG_TIDY NAMES clang-tidy-19 REQUIRED)
  find_program(LEAD_A1_CLANG_FORMAT NAMES clang-format-19 REQUIRED)
  find_program(LEAD_A1_LLVM_NM NAMES llvm-nm-19 REQUIRED)
  find_program(LEAD_A1_LLVM_READELF NAMES llvm-readelf-19 REQUIRED)
  set(lead_a1_native_inspector --readelf "${LEAD_A1_LLVM_READELF}")
endif()
find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
find_package(Threads REQUIRED)
include(cmake/Dependencies.cmake)
include(cmake/NativeCores.cmake)
set(CMAKE_CXX_CLANG_TIDY "${LEAD_A1_CLANG_TIDY};--warnings-as-errors=*")

add_library(lead_a1_core STATIC
  src/vi/firmware/firmware.cpp
  src/vi/firmware/image.cpp
)
target_include_directories(lead_a1_core PUBLIC src)
target_link_libraries(lead_a1_core PUBLIC lead_a1_quality PRIVATE lead_a1_lzo)

add_library(lead_a1_board STATIC src/vi/native_processors.cpp)
target_include_directories(lead_a1_board PUBLIC src)
target_link_libraries(lead_a1_board PUBLIC armv5::core sharc::core lead_a1_quality)

add_library(lead_a1_vm STATIC
  src/host/arm_native.cpp
  src/host/arm_register_slots.cpp
  src/host/eeprom_file.cpp
  src/host/native_object_cache.cpp
  src/host/sharc_native.cpp
  src/vi/board/mcu_startup_io.cpp
  src/vi/board/sharc_playback.cpp
  src/vi/dsp/board/sharc_application_io.cpp
  src/vi/dsp/board/sharc_worker.cpp
  src/vi/dsp/board/sharc_serial_link.cpp
  src/vi/dsp/board/sharc_tdm_link.cpp
  src/vi/dsp/execution.cpp
  src/vi/dsp/sharc_startup.cpp
  src/vi/dsp/sport_image_cache.cpp
  src/vi/firmware/os_arm_profile.cpp
  src/vi/firmware/os_start.cpp)
target_include_directories(lead_a1_vm SYSTEM PRIVATE ${LLVM_INCLUDE_DIRS})
target_link_libraries(lead_a1_vm PRIVATE lead_a1_core lead_a1_board lead_a1_hardware LLVM Threads::Threads)

add_executable(lead-a1-emu src/app/main.cpp src/app/native_core_check.cpp)
# Resolve LLVM through one shared library before the SHARC component archives.
target_link_libraries(lead-a1-emu PRIVATE lead_a1_vm LLVM lead_a1_core lead_a1_board)

add_library(lead_a1_host_pcm STATIC src/host/audio/dac_pcm.cpp)
target_include_directories(lead_a1_host_pcm PUBLIC src)
target_link_libraries(lead_a1_host_pcm PUBLIC lead_a1_quality)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(JACK REQUIRED IMPORTED_TARGET jack)
  add_library(lead_a1_jack STATIC
    src/host/linux/jack/endpoint.cpp
    src/host/linux/jack/midi_output.cpp
    src/host/linux/jack/midi_timing.cpp)
  target_include_directories(lead_a1_jack PUBLIC src)
  target_link_libraries(lead_a1_jack PUBLIC lead_a1_host_pcm PRIVATE PkgConfig::JACK)
  target_sources(lead-a1-emu PRIVATE src/app/jack_dac_capture.cpp src/app/jack_runtime.cpp)
  target_compile_definitions(lead-a1-emu PRIVATE LEAD_A1_HAVE_JACK=1)
  target_link_libraries(lead-a1-emu PRIVATE lead_a1_jack)
endif()

if(APPLE)
  find_library(LEAD_A1_AUDIOTOOLBOX AudioToolbox REQUIRED)
  add_library(lead_a1_coreaudio STATIC src/host/macos/audio/output.cpp)
  target_link_libraries(lead_a1_coreaudio PUBLIC lead_a1_host_pcm PRIVATE ${LEAD_A1_AUDIOTOOLBOX})
  target_sources(lead-a1-emu PRIVATE src/app/coreaudio_runtime.cpp)
  target_compile_definitions(lead-a1-emu PRIVATE LEAD_A1_HAVE_COREAUDIO=1)
  target_link_libraries(lead-a1-emu PRIVATE lead_a1_coreaudio)
endif()

add_library(lead_a1_hardware STATIC
  src/vi/board/contact_scan_port.cpp
  src/vi/board/cs3_command_port.cpp
  src/vi/board/pcm_output.cpp
  src/vi/board/midi_serial.cpp
  src/vi/board/panel_scan_port.cpp
  src/vi/board/pru_runtime.cpp
  src/vi/board/scheduler.cpp
  src/vi/board/spi_nor_link.cpp
  src/vi/board/spi_sharc_bus.cpp
  src/vi/board/spi_sharc_link.cpp
  src/vi/dsp/board/sharc_dma_fabric.cpp
  src/vi/dsp/board/sharc_playback_dma.cpp
  src/vi/dsp/memory/sharc_dma_arbiter.cpp
  src/vi/dsp/memory/sharc_iop_bridge.cpp
  src/vi/dsp/memory/sharc_iop_port.cpp
  src/vi/dsp/memory/sharc_memory.cpp
  src/vi/dsp/memory/sharc_memory_bus.cpp
  src/vi/dsp/memory/sharc_memory_view.cpp
  src/vi/dsp/peripherals/sharc_boot.cpp
  src/vi/dsp/peripherals/sharc_clock.cpp
  src/vi/dsp/peripherals/sharc_control.cpp
  src/vi/dsp/peripherals/sharc_dai_data.cpp
  src/vi/dsp/peripherals/sharc_dai_enable.cpp
  src/vi/dsp/peripherals/sharc_dai_interrupt.cpp
  src/vi/dsp/peripherals/sharc_dai_pin.cpp
  src/vi/dsp/peripherals/sharc_dai_timing.cpp
  src/vi/dsp/peripherals/sharc_dpi_routing.cpp
  src/vi/dsp/peripherals/sharc_idp_dma.cpp
  src/vi/dsp/peripherals/sharc_pcg.cpp
  src/vi/dsp/peripherals/sharc_pcg_signal.cpp
  src/vi/dsp/peripherals/sharc_pdap.cpp
  src/vi/dsp/peripherals/sharc_pdap_dma.cpp
  src/vi/dsp/peripherals/sharc_pdap_input.cpp
  src/vi/dsp/peripherals/sharc_picr.cpp
  src/vi/dsp/peripherals/sharc_power.cpp
  src/vi/dsp/peripherals/sharc_spi.cpp
  src/vi/dsp/peripherals/sharc_spi_bus.cpp
  src/vi/dsp/peripherals/sharc_spi_port.cpp
  src/vi/dsp/peripherals/sharc_sport.cpp
  src/vi/dsp/peripherals/sharc_sport_dma.cpp
  src/vi/dsp/peripherals/sharc_sport_pair.cpp
  src/vi/dsp/peripherals/sharc_sport_serial.cpp
  src/vi/mcu/aintc.cpp
  src/vi/mcu/edma.cpp
  src/vi/mcu/ehrpwm.cpp
  src/vi/mcu/gpio.cpp
  src/vi/mcu/i2c.cpp
  src/vi/mcu/mcasp.cpp
  src/vi/mcu/pll_reset_status.cpp
  src/vi/mcu/pru_control.cpp
  src/vi/mcu/pru_core.cpp
  src/vi/mcu/pru_ram.cpp
  src/vi/mcu/pruss_intc.cpp
  src/vi/mcu/psc.cpp
  src/vi/mcu/spi.cpp
  src/vi/mcu/spi_shift.cpp
  src/vi/mcu/syscfg.cpp
  src/vi/mcu/timer64p.cpp
  src/vi/mcu/uart.cpp
  src/vi/mcu/usb.cpp
  src/vi/memory.cpp
)
target_include_directories(lead_a1_hardware PUBLIC src)
target_link_libraries(lead_a1_hardware PUBLIC lead_a1_quality)

# Inline across owner, serial and DMA boundaries on Darwin. The linker must
# read the same bitcode dialect as Clang. Keep the cores and JITs independent.
if(APPLE AND LEAD_A1_SANITIZER STREQUAL "none")
  find_library(lead_a1_lto NAMES LTO PATHS ${LLVM_LIBRARY_DIRS} NO_DEFAULT_PATH NO_CACHE)
  if(lead_a1_lto)
    get_target_property(vi_sources lead_a1_vm SOURCES)
    list(FILTER vi_sources INCLUDE REGEX "^src/vi/")
    set_property(SOURCE ${vi_sources} APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Release>:-flto=full>")
    target_compile_options(lead_a1_hardware PRIVATE "$<$<CONFIG:Release>:-flto=full>")
    target_link_options(lead_a1_hardware INTERFACE
      "$<$<CONFIG:Release>:-flto=full>"
      "$<$<CONFIG:Release>:LINKER:-dead_strip,-lto_library,${lead_a1_lto}>")
  endif()
endif()

if(BUILD_TESTING)
  set(hardware_tests)
  function(lead_a1_test target source name library)
    add_executable(${target} ${source})
    target_link_libraries(${target} PRIVATE ${library})
    add_test(NAME ${name} COMMAND ${target})
    list(APPEND hardware_tests ${target})
    set(hardware_tests "${hardware_tests}" PARENT_SCOPE)
  endfunction()

  lead_a1_test(lead-a1-board-scheduler-test test/board_scheduler_test.cpp board_causal_event_scheduler lead_a1_hardware)
  lead_a1_test(lead-a1-dac-serial-test test/dac_serial_test.cpp board_dac_serial lead_a1_hardware)
  if(TARGET lead_a1_coreaudio)
    lead_a1_test(lead-a1-coreaudio-buffer-test test/coreaudio_pcm_buffer_test.cpp coreaudio_pcm_buffer lead_a1_coreaudio)
  endif()
  add_executable(lead-a1-jack-dac-capture-test test/jack_dac_capture_test.cpp src/app/jack_dac_capture.cpp)
  target_include_directories(lead-a1-jack-dac-capture-test PRIVATE src)
  target_link_libraries(lead-a1-jack-dac-capture-test PRIVATE lead_a1_quality)
  add_test(NAME jack_dac_capture COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/jack_dac_capture_test.py" $<TARGET_FILE:lead-a1-jack-dac-capture-test>)
  list(APPEND hardware_tests lead-a1-jack-dac-capture-test)
  if(TARGET lead_a1_jack)
    lead_a1_test(lead-a1-jack-clock-test test/jack_clock_test.cpp jack_pcm_and_midi_clock lead_a1_jack)
    add_executable(lead-a1-jack-firmware-peer EXCLUDE_FROM_ALL test/jack_firmware_peer.cpp)
    target_link_libraries(lead-a1-jack-firmware-peer PRIVATE lead_a1_quality PkgConfig::JACK)
  endif()
  lead_a1_test(lead-a1-panel-scan-test test/panel_scan_port_test.cpp board_panel_scan_port lead_a1_hardware)
  lead_a1_test(lead-a1-spi-sharc-bus-test test/spi_sharc_bus_test.cpp processor_shared_spi_sharc_bus lead_a1_hardware)
  lead_a1_test(lead-a1-spi-slave-boot-test test/spi_slave_boot_test.cpp sharc_spi_slave_boot_profile lead_a1_hardware)
  lead_a1_test(lead-a1-spi-sharc-link-test test/spi_sharc_link_test.cpp processor_spi_sharc_wires lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dma-fabric-test test/sharc_dma_fabric_test.cpp sharc_dma_real_producer_fabric lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dma-arbiter-test test/sharc_dma_arbiter_test.cpp sharc_dma_group_arbitration lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-idp-dma-test test/sharc_idp_dma_test.cpp sharc_idp_fifo_dma lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-pcg-test test/sharc_pcg_test.cpp sharc_pcg_source_clock_frames lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-picr-test test/sharc_picr_test.cpp sharc_programmable_interrupt_routing lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-sport-test test/sharc_sport_test.cpp sharc_sport_control_and_serial lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-sport-dma-test test/sharc_sport_dma_test.cpp sharc_sport_dma_channels lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-serial-link-test test/sharc_serial_link_test.cpp sharc_serial_audio_link lead_a1_vm)
  target_sources(lead-a1-sharc-serial-link-test PRIVATE test/sharc_serial_reference.cpp)
  target_link_libraries(lead-a1-sharc-serial-link-test PRIVATE LLVM lead_a1_board)
  lead_a1_test(lead-a1-sharc-dai-data-test test/sharc_dai_data_test.cpp sharc_dai_serial_data_routing lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dai-pin-test test/sharc_dai_pin_test.cpp sharc_dai_pin_data_routing lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-spi-port-test test/sharc_spi_port_test.cpp sharc_spi_control_buffers lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dpi-test test/sharc_dpi_routing_test.cpp sharc_dpi_pin_output_enable_routing lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-memory-bus-test test/sharc_memory_bus_test.cpp sharc_ram_bus_arbitration lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-spi-bus-test test/sharc_spi_bus_test.cpp sharc_spi_word_grants lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-boot-test test/sharc_boot_test.cpp sharc_boot_serial lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-memory-test test/sharc_memory_test.cpp sharc_memory lead_a1_hardware)
  lead_a1_test(lead-a1-spi-test test/spi_test.cpp spi_serial lead_a1_hardware)
  lead_a1_test(lead-a1-aintc-nesting-test test/aintc_nesting_test.cpp aintc_nesting lead_a1_hardware)
  lead_a1_test(lead-a1-aintc-test test/aintc_test.cpp aintc_mmio lead_a1_hardware)
  lead_a1_test(lead-a1-pll-reset-status-test test/pll_reset_status_test.cpp arm_pll_reset_status lead_a1_hardware)
  lead_a1_test(lead-a1-psc-test test/psc_test.cpp arm_psc lead_a1_hardware)
  lead_a1_test(lead-a1-pru-core-test test/pru_core_test.cpp pru_core lead_a1_hardware)
  lead_a1_test(lead-a1-timer64p-test test/timer64p_test.cpp arm_timer64p lead_a1_hardware)
  lead_a1_test(lead-a1-syscfg-test test/syscfg_test.cpp arm_boot_config lead_a1_hardware)
  lead_a1_test(lead-a1-gpio-test test/gpio_test.cpp gpio_mmio lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-clock-test test/sharc_clock_test.cpp sharc_clock lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-control-test test/sharc_control_test.cpp sharc_control lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dai-enable-test test/sharc_dai_enable_test.cpp sharc_dai_enable lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-dai-timing-test test/sharc_dai_timing_test.cpp sharc_dai_timing lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-pdap-test test/sharc_pdap_test.cpp sharc_pdap lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-iop-bridge-test test/sharc_iop_bridge_test.cpp sharc_iop_bridge lead_a1_hardware)
  lead_a1_test(lead-a1-sharc-power-test test/sharc_power_test.cpp sharc_power lead_a1_hardware)
  lead_a1_test(lead-a1-memory-test test/memory_test.cpp reference_memory lead_a1_hardware)
  lead_a1_test(lead-a1-mcu-startup-test test/mcu_startup_io_test.cpp arm_startup_mmio lead_a1_vm)
  target_link_libraries(lead-a1-mcu-startup-test PRIVATE LLVM lead_a1_board)
  lead_a1_test(lead-a1-arm-owner-grant-test test/arm_owner_grant_test.cpp arm_interrupt_owner_grant lead_a1_vm)
  target_link_libraries(lead-a1-arm-owner-grant-test PRIVATE LLVM lead_a1_board)
  add_test(NAME eeprom_persistence COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/eeprom_persistence_test.py" $<TARGET_FILE:lead-a1-mcu-startup-test>)
  lead_a1_test(lead-a1-native-cache-test test/native_object_cache_test.cpp native_object_cache lead_a1_vm)
  target_include_directories(lead-a1-native-cache-test PRIVATE src)
  target_include_directories(lead-a1-native-cache-test SYSTEM PRIVATE ${LLVM_INCLUDE_DIRS})
  target_link_libraries(lead-a1-native-cache-test PRIVATE lead_a1_quality LLVM Threads::Threads)
  lead_a1_test(lead-a1-sharc-image-cache-test test/sharc_image_cache_test.cpp sharc_image_cache lead_a1_vm)
  target_link_libraries(lead-a1-sharc-image-cache-test PRIVATE LLVM lead_a1_board)
  add_executable(lead-a1-arm-cache-test test/arm_native_cache_test.cpp)
  target_include_directories(lead-a1-arm-cache-test PRIVATE src)
  target_link_libraries(lead-a1-arm-cache-test PRIVATE lead_a1_quality lead_a1_vm LLVM lead_a1_board)
  add_test(NAME arm_native_object_reuse COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/native_object_reuse_test.py" 2 0
    $<TARGET_FILE:lead-a1-arm-cache-test>)
  list(APPEND hardware_tests lead-a1-arm-cache-test)
  lead_a1_test(lead-a1-firmware-test test/firmware_test.cpp firmware_structure lead_a1_core)
  lead_a1_test(lead-a1-image-test test/image_test.cpp image_sections lead_a1_core)
  add_test(NAME native_processors COMMAND lead-a1-emu --check-cores)
  add_test(NAME vm_native_object_reuse COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/native_object_reuse_test.py" 2 3
    $<TARGET_FILE:lead-a1-emu> --check-cores)
  lead_a1_test(lead-a1-sharc-worker-test test/sharc_worker_test.cpp sharc_worker_publication lead_a1_vm)
  target_link_libraries(lead-a1-sharc-worker-test PRIVATE LLVM lead_a1_board)
  lead_a1_test(lead-a1-sharc-owner-test test/sharc_startup_ram_window.cpp sharc_execution_owner lead_a1_vm)
  target_link_libraries(lead-a1-sharc-owner-test PRIVATE LLVM lead_a1_board)
  lead_a1_test(lead-a1-sharc-arm-publication-test test/sharc_arm_publication.cpp sharc_arm_publication lead_a1_vm)
  target_link_libraries(lead-a1-sharc-arm-publication-test PRIVATE LLVM lead_a1_board)
  add_executable(original-offline-ram test/original_offline_pcm.cpp
    test/offline_midi_workload.cpp src/app/jack_dac_capture.cpp)
  target_include_directories(original-offline-ram PRIVATE src)
  # Match the headless executable's shared LLVM link order.
  target_link_libraries(original-offline-ram PRIVATE lead_a1_quality lead_a1_vm LLVM lead_a1_core lead_a1_board)
  add_test(NAME offline_midi_workloads COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/offline_midi_workloads_test.py" $<TARGET_FILE:original-offline-ram>)
  list(APPEND hardware_tests original-offline-ram)
  add_test(NAME original_images COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/original_images.py" $<TARGET_FILE:lead-a1-emu>)
  set_tests_properties(original_images PROPERTIES SKIP_RETURN_CODE 77)
  if(LEAD_A1_SANITIZER STREQUAL "none")
    set(arm0_rss_limit_mib 3072)
  else()
    set(arm0_rss_limit_mib 5120)
  endif()
  add_test(NAME original_arm0_start COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/original_start.py" $<TARGET_FILE:lead-a1-emu>
    "${arm0_rss_limit_mib}")
  # The script allows 1,200 seconds for each of its two firmware launches.
  set_tests_properties(original_arm0_start PROPERTIES SKIP_RETURN_CODE 77 TIMEOUT 2450)
  add_test(NAME native_build COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/test/native_build.py"
    --build "${CMAKE_CURRENT_BINARY_DIR}" --sanitizer "${LEAD_A1_SANITIZER}"
    --nm "${LEAD_A1_LLVM_NM}" ${lead_a1_native_inspector}
    --binary $<TARGET_FILE:lead-a1-emu> --native $<TARGET_FILE:lead_a1_lzo>
    --native $<TARGET_FILE:armv5::core> --native $<TARGET_FILE:sharc::core>)
  add_test(NAME bootstrap_python COMMAND "${Python3_EXECUTABLE}" -B -m unittest
    discover -s test -p "test_*.py" -v)
  set_tests_properties(bootstrap_python PROPERTIES
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME original_reference COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/tools/references.py" --verify --allow-missing)
  set_tests_properties(original_reference PROPERTIES SKIP_RETURN_CODE 77)
  add_test(NAME unsupported_runtime COMMAND lead-a1-emu)
  set_tests_properties(unsupported_runtime PROPERTIES WILL_FAIL TRUE)
endif()

file(GLOB_RECURSE LEAD_A1_FORMAT_SOURCES CONFIGURE_DEPENDS
  "src/*.hpp" "src/*.cpp" "test/*.cpp")
add_custom_target(format-check
  COMMAND "${LEAD_A1_CLANG_FORMAT}" --dry-run --Werror ${LEAD_A1_FORMAT_SOURCES}
  VERBATIM)
if(BUILD_TESTING)
  add_custom_target(quality COMMAND "${CMAKE_CTEST_COMMAND}" --output-on-failure
    DEPENDS format-check lead-a1-emu ${hardware_tests} VERBATIM)
endif()

install(TARGETS lead-a1-emu RUNTIME DESTINATION bin)
install(PROGRAMS tools/lead-a1-ui DESTINATION bin)
install(FILES gui/__init__.py gui/parameters.py gui/snapshot.py gui/watch.py gui/table.py
  DESTINATION share/lead-a1-emu/gui)
install(FILES reference/parameters.json DESTINATION share/lead-a1-emu/reference)
install(FILES packaging/org.lead_a1_emu.Parameters.desktop DESTINATION share/applications)
install(FILES LICENSE THIRD_PARTY.txt README.txt cmake/native-cores.json
  DESTINATION share/doc/lead-a1-emu)
install(FILES LICENSES/LZO-GPL2.txt DESTINATION share/doc/lead-a1-emu/licenses)
