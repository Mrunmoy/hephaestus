// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/watchdog.hpp"

#include "hephaestus/drivers/watchdog_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_iwdg_driver s_iwdg{hephaestus::drivers::k_stm32h743_iwdg_desc,
                                              hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_iwdg_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void watchdog_init(const watchdog_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_iwdg.init(config);
}

void watchdog_feed()
{
    [[maybe_unused]] const std::int32_t rc = s_iwdg.feed();
}

} // namespace hal
} // namespace hephaestus
