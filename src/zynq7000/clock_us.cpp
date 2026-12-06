// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/clock_us.hpp"

#include "hephaestus/drivers/timer_driver.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::zynq_global_timer_driver s_global_timer{hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_global_timer_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void clock_us_init()
{
    if (s_global_timer.is_ready())
    {
        return;
    }
    const std::uint32_t periph_hz = system_core_clock / 2U;
    [[maybe_unused]] const std::int32_t rc = s_global_timer.init(periph_hz);
}

std::uint32_t clock_us()
{
    return s_global_timer.now_us_32();
}

} // namespace hal
} // namespace hephaestus
