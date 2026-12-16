# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(CMAKE_SIZE arm-none-eabi-size)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Select CPU flags based on target MCU (MSOS_TARGET) or standalone Hephaestus SOC.
if(MSOS_TARGET STREQUAL "pynq-z2" OR MSOS_TARGET STREQUAL "zedboard"
   OR HEPHAESTUS_SOC STREQUAL "zynq7000")
    set(CPU_FLAGS "-mcpu=cortex-a9 -mfpu=vfpv3-d16 -mfloat-abi=softfp")
elseif(MSOS_TARGET STREQUAL "stm32f407zgt6" OR HEPHAESTUS_SOC STREQUAL "stm32f407zgt6")
    set(CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mfloat-abi=soft -mno-unaligned-access")
elseif(MSOS_TARGET STREQUAL "stm32f746zgt6" OR HEPHAESTUS_SOC STREQUAL "stm32f746zgt6")
    # Cortex-M7 r0p1 with single-precision FPv5 (DS10916 §3.1). Hard-float ABI: every object
    # linked into an F746 image, including the consumer's, must use the same -mfloat-abi.
    set(CPU_FLAGS "-mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mno-unaligned-access")
elseif(MSOS_TARGET STREQUAL "stm32h743iit6" OR HEPHAESTUS_SOC STREQUAL "stm32h743iit6")
    set(CPU_FLAGS "-mcpu=cortex-m7 -mthumb -mfloat-abi=soft -mno-unaligned-access")
elseif(MSOS_TARGET STREQUAL "stm32f207zgt6" OR HEPHAESTUS_SOC STREQUAL "stm32f207zgt6")
    set(CPU_FLAGS "-mcpu=cortex-m3 -mthumb -mno-unaligned-access")
else()
    set(CPU_FLAGS "-mcpu=cortex-m3 -mthumb -mno-unaligned-access")
endif()

set(CMAKE_C_FLAGS_INIT "${CPU_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${CPU_FLAGS}")
set(CMAKE_ASM_FLAGS_INIT "${CPU_FLAGS}")

set(CMAKE_C_FLAGS_DEBUG "-Og -g3" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3" CACHE STRING "" FORCE)
set(CMAKE_C_FLAGS_RELEASE "-Os -DNDEBUG" CACHE STRING "" FORCE)
set(CMAKE_CXX_FLAGS_RELEASE "-Os -DNDEBUG" CACHE STRING "" FORCE)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
