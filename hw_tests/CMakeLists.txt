# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

function(hephaestus_add_hw_suite TARGET_NAME SOC_DIR LINKER_SCRIPT)
    add_executable(${TARGET_NAME} ${ARGN})
    target_include_directories(${TARGET_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_SOURCE_DIR}/include
    )
    target_compile_options(${TARGET_NAME} PRIVATE
        -fno-exceptions
        -fno-rtti
        -fno-unwind-tables
    )
    target_link_libraries(${TARGET_NAME} PRIVATE
        hephaestus::hal
        hephaestus::drivers
    )
    target_link_options(${TARGET_NAME} PRIVATE
        -T${LINKER_SCRIPT}
        -Wl,--gc-sections
        --specs=nosys.specs
        --specs=nano.specs
        -nostartfiles
    )
    set_target_properties(${TARGET_NAME} PROPERTIES
        SUFFIX ".elf"
        LINK_DEPENDS "${LINKER_SCRIPT}"
    )
    if(CMAKE_OBJCOPY)
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}>
                ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.bin
            COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET_NAME}>
                ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.hex
        )
    endif()
    if(CMAKE_SIZE)
        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
            COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}>
        )
    endif()
endfunction()

if(HEPHAESTUS_SOC STREQUAL "zynq7000")
    set(_startup ${CMAKE_CURRENT_SOURCE_DIR}/startup/zynq7000)
    hephaestus_add_hw_suite(hephaestus_zynq_hw_suite zynq7000 ${_startup}/linker.ld
        zynq_pynq_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
        ${_startup}/board_pynq_z2.cpp
    )
    set(HEPHAESTUS_ENDURANCE_SECONDS 0 CACHE STRING
        "PYNQ endurance image length in seconds. Zero keeps the regression suite.")
    hephaestus_add_hw_suite(hephaestus_zynq_endurance zynq7000 ${_startup}/linker.ld
        zynq_pynq_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
        ${_startup}/board_pynq_z2.cpp
    )
    target_compile_definitions(hephaestus_zynq_endurance PRIVATE
        HEPHAESTUS_ENDURANCE_SECONDS=${HEPHAESTUS_ENDURANCE_SECONDS})
    hephaestus_add_hw_suite(hephaestus_zynq_emu_suite zynq7000 ${_startup}/linker.ld
        zynq_emu_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
        ${_startup}/board_pynq_z2.cpp
    )
    # Selective-link consumers. They share startup and the clock setup, and
    # --gc-sections drops every driver the caller does not reference.
    hephaestus_add_hw_suite(hephaestus_zynq_gpio_only zynq7000 ${_startup}/linker.ld
        ${CMAKE_SOURCE_DIR}/examples/standalone/gpio_only.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
    hephaestus_add_hw_suite(hephaestus_zynq_usb_host_only zynq7000 ${_startup}/linker.ld
        ${CMAKE_SOURCE_DIR}/examples/standalone/usb_host_only.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
elseif(HEPHAESTUS_SOC STREQUAL "stm32f207zgt6")
    set(_startup ${CMAKE_CURRENT_SOURCE_DIR}/startup/stm32f207zgt6)
    hephaestus_add_hw_suite(hephaestus_stm32f207_hw_suite stm32f207zgt6 ${_startup}/linker.ld
        stm32f207_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
elseif(HEPHAESTUS_SOC STREQUAL "stm32f407zgt6")
    set(_startup ${CMAKE_CURRENT_SOURCE_DIR}/startup/stm32f407zgt6)
    hephaestus_add_hw_suite(hephaestus_stm32f407_hw_suite stm32f407zgt6 ${_startup}/linker.ld
        stm32f407_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
elseif(HEPHAESTUS_SOC STREQUAL "stm32f746zgt6")
    # RAM images (linker_ram.ld): loaded by the debugger, nothing written to flash.
    set(_startup ${CMAKE_CURRENT_SOURCE_DIR}/startup/stm32f746zgt6)
    # Each entry is "<target>:<source>"; stm32f746_eth_sram1 is the cached-SRAM1 arena variant.
    set(_f746_images
        stm32f746_suite:stm32f746_suite.cpp
        stm32f746_eth:stm32f746_eth.cpp
        stm32f746_eth_sram1:stm32f746_eth.cpp
        stm32f746_iwdg:stm32f746_watchdog.cpp
        stm32f746_wwdg:stm32f746_watchdog.cpp
        stm32f746_storage:stm32f746_storage.cpp
    )
    foreach(_entry IN LISTS _f746_images)
        string(REPLACE ":" ";" _parts "${_entry}")
        list(GET _parts 0 _image)
        list(GET _parts 1 _source)
        hephaestus_add_hw_suite(hephaestus_${_image} stm32f746zgt6 ${_startup}/linker_ram.ld
            ${_source}
            ${_startup}/startup.s
            ${_startup}/system_init.cpp
        )
        # The suites reach the SoC environment (soc::env) the HAL binding already owns.
        target_include_directories(hephaestus_${_image} PRIVATE ${CMAKE_SOURCE_DIR}/src)
    endforeach()
    target_compile_definitions(hephaestus_stm32f746_eth_sram1 PRIVATE HEPH_ETH_ARENA_SRAM1=1)
    target_compile_definitions(hephaestus_stm32f746_iwdg PRIVATE HEPH_WDG_MODE=1)
    target_compile_definitions(hephaestus_stm32f746_wwdg PRIVATE HEPH_WDG_MODE=2)
elseif(HEPHAESTUS_SOC STREQUAL "stm32h743iit6")
    set(_startup ${CMAKE_CURRENT_SOURCE_DIR}/startup/stm32h743iit6)
    hephaestus_add_hw_suite(hephaestus_stm32h743_hw_suite stm32h743iit6 ${_startup}/linker.ld
        stm32h743_suite.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
    hephaestus_add_hw_suite(hephaestus_stm32h743_silicon stm32h743iit6 ${_startup}/linker.ld
        stm32h743_silicon.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
    hephaestus_add_hw_suite(hephaestus_stm32h743_dcache stm32h743iit6 ${_startup}/linker.ld
        stm32h743_dcache.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
    hephaestus_add_hw_suite(hephaestus_stm32h743_sdmmc stm32h743iit6 ${_startup}/linker.ld
        stm32h743_sdmmc.cpp
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
else()
    message(FATAL_ERROR "Unsupported HEPHAESTUS_SOC='${HEPHAESTUS_SOC}' for hw_tests")
endif()
