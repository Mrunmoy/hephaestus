// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once

#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/uart.hpp"

#include <cstdint>

// NUCLEO-F746ZG (UM1974 §6.5, §6.6, §6.9): LD1 green PB0, B1 user button PC13 (active high),
// ST-LINK virtual COM port on USART3 PD8/PD9.
namespace board
{
inline constexpr bool k_has_led = true;
inline constexpr hephaestus::hal::gpio_port k_led_port = hephaestus::hal::gpio_port::B;
inline constexpr std::uint8_t k_led_pin = 0U;
inline constexpr bool k_led_active_low = false;
inline constexpr hephaestus::hal::gpio_port k_input_port = hephaestus::hal::gpio_port::C;
inline constexpr std::uint8_t k_input_pin = 13U;
inline constexpr hephaestus::hal::uart_id k_console = hephaestus::hal::uart_id::usart3;
inline const hephaestus::drivers::stm32_dma_v2_descriptor& dma_desc()
{
    return hephaestus::drivers::k_stm32f746_dma_desc;
}
} // namespace board
