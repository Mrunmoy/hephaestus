# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

# Portable core and IP drivers compiled for BOTH host simulation tests AND all
# embedded SoC targets (zero dynamic allocation, no exceptions, no RTTI).
add_library(hephaestus_drivers STATIC
    core/mmio_bus.cpp
    core/platform_env.cpp
    core/ownership.cpp
    drivers/core/cache.cpp
    drivers/core/stm32_system_info.cpp
    drivers/clock/stm32_rcc.cpp
    drivers/clock/stm32f7_clock_tree.cpp
    drivers/clock/zynq_slcr.cpp
    drivers/gpio/stm32_gpio.cpp
    drivers/gpio/zynq_gpio.cpp
    drivers/gpio/stm32_exti.cpp
    drivers/crc/stm32_crc.cpp
    drivers/rng/stm32_rng.cpp
    drivers/can/stm32_bxcan.cpp
    drivers/watchdog/stm32_iwdg.cpp
    drivers/watchdog/zynq_swdt.cpp
    drivers/watchdog/stm32_wwdg.cpp
    drivers/dac/stm32_dac.cpp
    drivers/rtc/stm32_rtc.cpp
    drivers/timer/stm32_timer.cpp
    drivers/timer/zynq_ttc.cpp
    drivers/timer/zynq_global_timer.cpp
    drivers/timer/stm32_tim_channels.cpp
    drivers/uart/stm32_uart.cpp
    drivers/uart/cadence_uart.cpp
    drivers/dma/stm32_dma_v2.cpp
    drivers/dma/stm32_mdma.cpp
    drivers/dma/stm32_bdma.cpp
    drivers/spi/stm32_spi_h7.cpp
    drivers/i2c/stm32_i2c_v2.cpp
    drivers/adc/stm32_adc_h7.cpp
    drivers/dma/pl330_dma.cpp
    drivers/spi/stm32_spi.cpp
    drivers/spi/cadence_spi.cpp
    drivers/i2c/stm32_i2c_v1.cpp
    drivers/i2c/cadence_i2c.cpp
    drivers/flash/stm32_flash_v1.cpp
    drivers/flash/stm32_flash_h7.cpp
    drivers/flash/zynq_qspi.cpp
    drivers/adc/stm32_adc_v2.cpp
    drivers/adc/zynq_xadc.cpp
    drivers/sd/stm32_sdio.cpp
    drivers/sd/stm32_sdmmc_h7.cpp
    drivers/sd/zynq_sdhci.cpp
    drivers/sd/stm32_sd_spi.cpp
    drivers/eth/zynq_gem.cpp
    drivers/eth/stm32_eth.cpp
    drivers/eth/eth_phy.cpp
    drivers/usb/dwc2_device.cpp
    drivers/usb/dwc2_host.cpp
    drivers/usb/chipidea_device.cpp
    drivers/usb/chipidea_host.cpp
)

target_include_directories(hephaestus_drivers PUBLIC
    $<BUILD_INTERFACE:${HEPHAESTUS_ROOT_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(hephaestus_drivers PUBLIC cxx_std_20)
hephaestus_apply_warnings(hephaestus_drivers)
hephaestus_apply_embedded_flags(hephaestus_drivers)

set_target_properties(hephaestus_drivers PROPERTIES EXPORT_NAME drivers)
add_library(hephaestus::drivers ALIAS hephaestus_drivers)

# Host builds pair hephaestus_drivers with an interface hephaestus::hal target
# so tests/host can link legacy mocks while tests/core & tests/drivers test
# the compiled production library directly.
if(HEPHAESTUS_SOC STREQUAL "host")
    add_library(hephaestus_hal INTERFACE)
    target_include_directories(hephaestus_hal INTERFACE
        $<BUILD_INTERFACE:${HEPHAESTUS_ROOT_DIR}/include>
        $<INSTALL_INTERFACE:include>
    )
    target_link_libraries(hephaestus_hal INTERFACE hephaestus_drivers)
    target_compile_features(hephaestus_hal INTERFACE cxx_std_20)
    set_target_properties(hephaestus_hal PROPERTIES EXPORT_NAME hal)
    add_library(hephaestus::hal ALIAS hephaestus_hal)
    return()
endif()

set(HAL_SRC_DIR ${HEPHAESTUS_SOC})

add_library(hephaestus_hal STATIC
    ${HAL_SRC_DIR}/soc_env.cpp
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

if(HEPHAESTUS_SOC STREQUAL "stm32h743iit6")
    target_sources(hephaestus_hal PRIVATE ${HAL_SRC_DIR}/bdma.cpp)
endif()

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

target_link_libraries(hephaestus_hal PUBLIC hephaestus_drivers)

target_include_directories(hephaestus_hal PUBLIC
    $<BUILD_INTERFACE:${HEPHAESTUS_ROOT_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_features(hephaestus_hal PUBLIC cxx_std_20)
hephaestus_apply_warnings(hephaestus_hal)
hephaestus_apply_embedded_flags(hephaestus_hal)

set_target_properties(hephaestus_hal PROPERTIES EXPORT_NAME hal)
add_library(hephaestus::hal ALIAS hephaestus_hal)
