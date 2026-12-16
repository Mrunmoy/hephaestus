# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Standalone qualification consumer: the published Charon v0.2.0 ARM package on the installed
# Hephaestus STM32F746 package. Not part of the Hephaestus root build. See README.md.

cmake_minimum_required(VERSION 3.20)
project(charon_on_hephaestus_f746 LANGUAGES C CXX ASM)

if(NOT CMAKE_CROSSCOMPILING)
    message(FATAL_ERROR "Configure with the Hephaestus arm-none-eabi toolchain file and "
                        "-DHEPHAESTUS_SOC=stm32f746zgt6 (see README.md).")
endif()
if(NOT HEPHAESTUS_SOC STREQUAL "stm32f746zgt6")
    message(FATAL_ERROR "HEPHAESTUS_SOC must be stm32f746zgt6 so the toolchain selects "
                        "-mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard.")
endif()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE MinSizeRel CACHE STRING "" FORCE)
endif()
# Both packages ship MinSizeRel archives only.
set(CMAKE_MAP_IMPORTED_CONFIG_DEBUG MinSizeRel)
set(CMAKE_MAP_IMPORTED_CONFIG_RELEASE MinSizeRel)
set(CMAKE_MAP_IMPORTED_CONFIG_RELWITHDEBINFO MinSizeRel)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Startup, clock tree, and the RAM linker script are reused by path from the Hephaestus tree.
get_filename_component(_heph_default "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(HEPHAESTUS_SOURCE_DIR "${_heph_default}" CACHE PATH "Hephaestus source tree (startup reuse)")
set(CONSUMER_SECONDS 120 CACHE STRING "Poll-loop length after ETH_READY, seconds")
# Charon's receive-to-transmit path (TCP segment in, ACK and echo out) used all of an 8 KiB stack
# on the first hardware run. 16 KiB still fits beside the DTCM DMA arena.
set(CONSUMER_STACK_BYTES 16384 CACHE STRING "Main stack size, bytes (linker_ram.ld _stack_size)")

find_package(hephaestus 0.2.0 CONFIG REQUIRED)
find_package(charon 0.2.0 EXACT CONFIG REQUIRED)

set(_startup "${HEPHAESTUS_SOURCE_DIR}/hw_tests/startup/stm32f746zgt6")
set(_linker "${_startup}/linker_ram.ld")

add_executable(charon_consumer
    main.cpp
    ${_startup}/startup.s
    ${_startup}/system_init.cpp
)
target_include_directories(charon_consumer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${HEPHAESTUS_SOURCE_DIR}/hw_tests # common/test_harness.hpp (header-only, public HAL only)
)
target_compile_definitions(charon_consumer PRIVATE CONSUMER_SECONDS=${CONSUMER_SECONDS})
target_compile_options(charon_consumer PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-unwind-tables
        -fno-threadsafe-statics -fno-use-cxa-atexit -Wall -Wextra>
    -ffunction-sections -fdata-sections
)
target_link_libraries(charon_consumer PRIVATE
    charon::tcp
    charon::udp
    charon::icmp
    charon::ipv4
    charon::arp
    charon::eth
    charon::netif
    charon::core
    hephaestus::hal
    hephaestus::drivers
)
target_link_options(charon_consumer PRIVATE
    -Wl,--defsym=_stack_size=${CONSUMER_STACK_BYTES}
    -T${_linker}
    -Wl,--gc-sections
    -Wl,-Map=$<TARGET_FILE_DIR:charon_consumer>/charon_consumer.map
    --specs=nosys.specs
    --specs=nano.specs
    -nostartfiles
)
set_target_properties(charon_consumer PROPERTIES SUFFIX ".elf" LINK_DEPENDS "${_linker}")

find_program(ARM_NM arm-none-eabi-nm REQUIRED)
add_custom_command(TARGET charon_consumer POST_BUILD
    COMMAND ${CMAKE_SIZE} -A -x $<TARGET_FILE:charon_consumer>
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:charon_consumer>
    COMMAND ${CMAKE_COMMAND} -DNM=${ARM_NM} -DELF=$<TARGET_FILE:charon_consumer>
            -P ${CMAKE_CURRENT_SOURCE_DIR}/check_no_alloc.cmake
    VERBATIM
)
