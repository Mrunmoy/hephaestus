// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once

#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/uart.hpp"

#include <cstdint>

namespace board
{
inline constexpr bool k_has_led = true;
inline constexpr hephaestus::hal::gpio_port k_led_port = hephaestus::hal::gpio_port::C;
inline constexpr std::uint8_t k_led_pin = 13U;
inline constexpr bool k_led_active_low = false;
inline constexpr hephaestus::hal::gpio_port k_input_port = hephaestus::hal::gpio_port::A;
inline constexpr std::uint8_t k_input_pin = 0U;
inline constexpr hephaestus::hal::uart_id k_console = hephaestus::hal::uart_id::usart1;
inline const hephaestus::drivers::stm32_dma_v2_descriptor& dma_desc()
{
    return hephaestus::drivers::k_stm32f207_dma_desc;
}
} // namespace board
