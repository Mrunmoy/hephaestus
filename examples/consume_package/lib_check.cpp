// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"

#include <cstdint>

namespace hephaestus_consume
{
std::int32_t smoke_status_check(std::int32_t code, hephaestus::hal::gpio_port port)
{
    if (!hephaestus::hal::error::is_ok(code))
    {
        return code;
    }
    if (port == hephaestus::hal::gpio_port::A)
    {
        return hephaestus::hal::error::k_ok;
    }
    return hephaestus::hal::error::k_invalid;
}
} // namespace hephaestus_consume
