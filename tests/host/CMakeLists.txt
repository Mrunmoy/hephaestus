# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

add_executable(hephaestus_hal_tests
    test_gpio.cpp
    test_watchdog.cpp
    test_uart.cpp
    test_rcc.cpp
    test_dma.cpp
    test_spi.cpp
    test_i2c.cpp
    test_rng.cpp
    test_adc.cpp
    test_usb.cpp
    test_usb_host.cpp
    test_usb_ep0.cpp
    test_usb_bulk.cpp
    test_sdio.cpp
    test_sd_spi.cpp
    test_crc.cpp
    test_flash.cpp
    test_gic_spi.cpp
    test_periph_irq.cpp
    test_timer.cpp
    test_rtc.cpp
    test_uart_tx_ring.cpp
    mock_gpio.cpp
    mock_watchdog.cpp
    mock_uart.cpp
    mock_rcc.cpp
    mock_dma.cpp
    mock_spi.cpp
    mock_i2c.cpp
    mock_timer.cpp
    mock_rng.cpp
    mock_rtc.cpp
    mock_adc.cpp
    mock_usb.cpp
    mock_usb_host.cpp
    mock_usb_ep0.cpp
    mock_usb_bulk.cpp
    mock_sdio.cpp
    mock_sd_spi.cpp
    mock_crc.cpp
    mock_flash.cpp
    mock_gic_spi.cpp
    mock_periph_irq.cpp
    mock_clock_us.cpp
)

target_include_directories(hephaestus_hal_tests PRIVATE
    ${HEPHAESTUS_ROOT_DIR}/include
    ${HEPHAESTUS_ROOT_DIR}/src/zynq7000
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(hephaestus_hal_tests PRIVATE
    hephaestus::hal
    GTest::gtest_main
)

hephaestus_apply_warnings(hephaestus_hal_tests)

gtest_discover_tests(hephaestus_hal_tests)
