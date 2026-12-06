// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// TIM5 free-running 1 MHz clock for latency measurement.

#include "hephaestus/hal/clock_us.hpp"

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/timer.hpp"
#include "soc_env.hpp"

// ── file-local ───────────────────────────────────────────────
namespace
{
bool g_clock_ready = false;
}

namespace hephaestus
{
namespace hal
{
// ── time ─────────────────────────────────────────────────────
void clock_us_init()
{
    if (g_clock_ready)
    {
        return;
    }

    rcc_enable_timer_clock(timer_id::tim5);

    // When APB1 prescaler != 1, timer clocks run at 2x APB1 (RM0433 §8.5);
    // when APB1 prescaler == 1 (e.g. HSI fallback), timer clocks equal APB1.
    const std::uint32_t queried =
        soc::rcc_gate().peripheral_clock_hz(drivers::clock_token_timer(timer_id::tim5));
    const std::uint32_t timer_hz = (queried >= 1000000U) ? queried : (system_core_clock / 2u);
    const std::uint32_t presc = (timer_hz / 1000000u);
    timer_config cfg{};
    cfg.id = timer_id::tim5;
    cfg.prescaler = static_cast<std::uint16_t>(presc > 0 ? (presc - 1u) : 0u);
    cfg.period = 0xFFFFFFFFu;
    cfg.auto_reload = true;
    cfg.one_pulse = false;
    timer_init(cfg);
    timer_set_count(timer_id::tim5, 0);
    // timer_init leaves counter stopped on some paths — start via CEN in CR1.
    // Use timer_start with null callback for free-run: Tim5 needs CEN set.
    // Direct: timer_get_count works after timer_init if CEN set in timer_init.
    timer_start(timer_id::tim5, nullptr, nullptr);

    g_clock_ready = true;
}

std::uint32_t clock_us()
{
    if (!g_clock_ready)
    {
        return 0;
    }

    return timer_get_count(timer_id::tim5);
}

} // namespace hal
} // namespace hephaestus
