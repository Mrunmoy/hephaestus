// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "app_env.hpp"
#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstdint>

int main()
{
    app_env platform;
    hephaestus::drivers::stm32h7_bdma bdma(platform.env);
    alignas(32) std::uint8_t src[32] = {};
    alignas(32) std::uint8_t dst[32] = {};
    src[0] = 0xA5U;
    const std::int32_t rc = bdma.copy_m2m(0U, reinterpret_cast<std::uintptr_t>(src),
                                          reinterpret_cast<std::uintptr_t>(dst), 32U, 1000U);
    const std::int32_t stop = bdma.stop(0U);
    if (rc == hephaestus::hal::error::k_device_owned ||
        stop == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (rc != hephaestus::hal::error::k_ok || stop != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    return dst[0] == src[0] ? 0 : 1;
}
