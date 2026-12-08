// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "board.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"

int main()
{
    hephaestus::hal::rcc_enable_gpio_clock(board::k_input_port);
    hephaestus::hal::gpio_config pin{};
    pin.port = board::k_input_port;
    pin.pin = board::k_input_pin;
    pin.mode = hephaestus::hal::pin_mode::input;
    pin.pull = hephaestus::hal::pull_mode::up;
    hephaestus::hal::gpio_init(pin);
    const bool high = hephaestus::hal::gpio_read(board::k_input_port, board::k_input_pin);
    return high ? 0 : 0;
}
