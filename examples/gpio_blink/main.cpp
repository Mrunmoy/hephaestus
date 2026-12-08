// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "board.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_gpio_clock(board::k_led_port);
    hephaestus::hal::gpio_config led{};
    led.port = board::k_led_port;
    led.pin = board::k_led_pin;
    led.mode = hephaestus::hal::pin_mode::output;
    hephaestus::hal::gpio_init(led);
    if (board::k_led_active_low)
    {
        hephaestus::hal::gpio_set(board::k_led_port, board::k_led_pin);
    }
    for (;;)
    {
        hephaestus::hal::gpio_toggle(board::k_led_port, board::k_led_pin);
        for (volatile std::uint32_t spin = 0U; spin < 200000U; spin = spin + 1U)
        {
        }
    }
}
