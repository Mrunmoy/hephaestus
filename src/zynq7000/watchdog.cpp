// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/watchdog.hpp"

#include "hephaestus/drivers/watchdog_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::zynq_swdt_driver s_swdt{hephaestus::drivers::k_zynq7000_swdt_desc,
                                             hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_swdt_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void watchdog_init(const watchdog_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_swdt.init(config, true, false);
}

void watchdog_feed()
{
    [[maybe_unused]] const std::int32_t rc = s_swdt.feed();
}

} // namespace hal
} // namespace hephaestus
