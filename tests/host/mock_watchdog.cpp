// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock Watchdog implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/watchdog.cpp at link time.

#include "hephaestus/hal/watchdog.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void watchdog_init(const watchdog_config& config)
{
    ::hephaestus::test::g_watchdog_init_calls.push_back({
        static_cast<std::uint8_t>(config.prescaler),
        config.reload_value,
    });
}

void watchdog_feed()
{
    ++::hephaestus::test::g_watchdog_feed_count;
}
} // namespace hal
} // namespace hephaestus
