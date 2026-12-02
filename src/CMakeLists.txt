# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

# Host builds produce a header-only interface for include-path consumers; SoC
# static libraries are produced when HEPHAESTUS_SOC selects a silicon target.

if(HEPHAESTUS_SOC STREQUAL "host")
    add_library(hephaestus_hal INTERFACE)
    target_include_directories(hephaestus_hal INTERFACE
        $<BUILD_INTERFACE:${HEPHAESTUS_ROOT_DIR}/include>
        $<INSTALL_INTERFACE:include>
    )
    target_compile_features(hephaestus_hal INTERFACE cxx_std_20)
    set_target_properties(hephaestus_hal PROPERTIES EXPORT_NAME hal)
    add_library(hephaestus::hal ALIAS hephaestus_hal)
    return()
endif()

set(HAL_SRC_DIR ${HEPHAESTUS_SOC})

add_library(hephaestus_hal STATIC
    ${HAL_SRC_DIR}/gpio.cpp
    ${HAL_SRC_DIR}/uart.cpp
    ${HAL_SRC_DIR}/rcc.cpp
    ${HAL_SRC_DIR}/watchdog.cpp
    ${HAL_SRC_DIR}/dma.cpp
    ${HAL_SRC_DIR}/spi.cpp
    ${HAL_SRC_DIR}/i2c.cpp
    ${HAL_SRC_DIR}/timer.cpp
    ${HAL_SRC_DIR}/clock_us.cpp
    ${HAL_SRC_DIR}/rng.cpp
    ${HAL_SRC_DIR}/rtc.cpp
    ${HAL_SRC_DIR}/adc.cpp
    ${HAL_SRC_DIR}/usb.cpp
    ${HAL_SRC_DIR}/usb_ep0.cpp
    ${HAL_SRC_DIR}/usb_bulk.cpp
    ${HAL_SRC_DIR}/usb_host.cpp
    ${HAL_SRC_DIR}/sdio.cpp
    ${HAL_SRC_DIR}/sd_spi.cpp
    ${HAL_SRC_DIR}/crc.cpp
    ${HAL_SRC_DIR}/flash.cpp
)

if(HEPHAESTUS_SOC STREQUAL "zynq7000")
    target_sources(hephaestus_hal PRIVATE
        ${HAL_SRC_DIR}/gic_spi.cpp
        ${HAL_SRC_DIR}/irq_adapter_gic.cpp
        ${HAL_SRC_DIR}/bare_irq.s
        ${HAL_SRC_DIR}/bare_irq_dispatch.cpp
        ${HAL_SRC_DIR}/cache_a9.cpp
        ${HAL_SRC_DIR}/qspi_flash.cpp
        ${HAL_SRC_DIR}/gem.cpp
    )
    set_source_files_properties(${HAL_SRC_DIR}/bare_irq.s PROPERTIES LANGUAGE ASM)
else()
    target_sources(hephaestus_hal PRIVATE
        ${HAL_SRC_DIR}/gic_spi.cpp
    )
endif()

target_include_directories(hephaestus_hal PUBLIC
    $<BUILD_INTERFACE:${HEPHAESTUS_ROOT_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(hephaestus_hal PUBLIC cxx_std_20)
hephaestus_apply_warnings(hephaestus_hal)
hephaestus_apply_embedded_flags(hephaestus_hal)

set_target_properties(hephaestus_hal PROPERTIES EXPORT_NAME hal)
add_library(hephaestus::hal ALIAS hephaestus_hal)
