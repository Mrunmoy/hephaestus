# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

add_executable(hephaestus_driver_tests
    test_cache.cpp
    test_clock_control.cpp
    test_gpio_driver.cpp
    test_crc_driver.cpp
    test_rng_driver.cpp
    test_exti_driver.cpp
    test_system_info.cpp
    test_bxcan_driver.cpp
    test_watchdog_driver.cpp
    test_wwdg_driver.cpp
    test_dac_driver.cpp
    test_rtc_driver.cpp
    test_timer_driver.cpp
    test_tim_channel_driver.cpp
    test_uart_driver.cpp
    test_dma_driver.cpp
    test_time_span.cpp
    test_spi_driver.cpp
    test_i2c_driver.cpp
    test_flash_driver.cpp
    test_stm32f746_platform.cpp
    test_adc_driver.cpp
    test_sd_driver.cpp
    test_gem_driver.cpp
    test_eth_driver.cpp
    test_usb_dwc2_driver.cpp
    test_usb_chipidea_driver.cpp
)

target_link_libraries(hephaestus_driver_tests PRIVATE
    hephaestus_sim
    hephaestus::hal
    GTest::gtest_main
)

hephaestus_apply_warnings(hephaestus_driver_tests)
if(HEPHAESTUS_ENABLE_SANITIZERS)
    target_compile_options(hephaestus_driver_tests PRIVATE
        -fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
    target_link_options(hephaestus_driver_tests PRIVATE
        -fsanitize=address,undefined -fno-sanitize=vptr)
endif()
if(HEPHAESTUS_ENABLE_TSAN)
    target_compile_options(hephaestus_driver_tests PRIVATE
        -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(hephaestus_driver_tests PRIVATE
        -fsanitize=thread)
endif()

gtest_discover_tests(hephaestus_driver_tests)
