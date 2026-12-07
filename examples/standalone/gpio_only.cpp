// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gpio.hpp"

int main()
{
    const hephaestus::hal::gpio_config config{};
    hephaestus::hal::gpio_init(config);
    return 0;
}
