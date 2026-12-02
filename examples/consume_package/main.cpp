// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"

#include <cstdio>

int main()
{
    using hephaestus::hal::error::is_ok;
    using hephaestus::hal::error::k_ok;

    const std::int32_t status = k_ok;
    if (!is_ok(status))
    {
        return 1;
    }

    // Header-only smoke: enum is visible from the installed package.
    const auto port = hephaestus::hal::gpio_port::A;
    std::printf("hephaestus consume ok port=%u\n", static_cast<unsigned>(port));
    return 0;
}
