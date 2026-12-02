// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 free-running microsecond clock via Cortex-A9 Global Timer.
//
// Private Timer is reserved for SysTick. TTC counters are 16-bit. The Global
// Timer (PERIPHBASE+0x200) is 64-bit, clocked at PERIPHCLK = CPU/2.

#include "hephaestus/hal/clock_us.hpp"

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_global_timer_base = 0xF8F00200u;
constexpr std::uint32_t k_counter_low = k_global_timer_base + 0x00u;
constexpr std::uint32_t k_counter_high = k_global_timer_base + 0x04u;
constexpr std::uint32_t k_control = k_global_timer_base + 0x08u;

constexpr std::uint32_t k_timer_enable = 1u << 0;

bool g_clock_ready = false;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}
} // namespace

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

    // PERIPHCLK = CPU_CLK / 2. Prescaler counts (N+1) PERIPHCLK per tick.
    const std::uint32_t periph_hz = system_core_clock / 2u;
    std::uint32_t presc = 0;
    if (periph_hz >= 1000000u)
    {
        presc = (periph_hz / 1000000u) - 1u;
    }
    if (presc > 255u)
    {
        presc = 255u;
    }

    reg(k_control) = 0;
    reg(k_counter_low) = 0;
    reg(k_counter_high) = 0;
    reg(k_control) = k_timer_enable | ((presc & 0xFFu) << 8);

    g_clock_ready = true;
}

std::uint32_t clock_us()
{
    if (!g_clock_ready)
    {
        return 0;
    }

    return reg(k_counter_low);
}

} // namespace hal
} // namespace hephaestus
