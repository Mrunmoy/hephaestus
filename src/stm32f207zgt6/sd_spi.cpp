// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sd_spi.hpp"

#include "hephaestus/drivers/sd_driver.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_sd_spi s_sd_spi{hephaestus::drivers::k_stm32f207_sd_spi_desc,
                                           hephaestus::soc::env(), hephaestus::soc::spi_driver(),
                                           hephaestus::soc::gpio_driver()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_sd_spi>);
} // namespace

namespace hephaestus::hal
{

sdio_error sd_spi_hw_bringup() noexcept
{
    return s_sd_spi.bringup();
}

sd_spi_host& sd_spi_hw_host() noexcept
{
    return s_sd_spi;
}

} // namespace hephaestus::hal
