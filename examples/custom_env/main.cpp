// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

int main()
{
    hephaestus::core::direct_mmio_bus bus;
    hephaestus::core::null_irq_guard guard;
    hephaestus::core::null_irq_controller irqs;
    hephaestus::core::null_clock_gate clocks;
    hephaestus::core::null_dma_cache_ops cache;
    hephaestus::core::null_monotonic_clock clock;
    const hephaestus::core::environment env{&bus, &guard, &irqs, &clocks, &cache, &clock};
    if (!env.is_complete())
    {
        return 1;
    }
    if (hephaestus::hal::error::k_device_owned >= 0)
    {
        return 2;
    }
    return clocks.enable_peripheral(0U) == hephaestus::hal::error::k_no_sys ? 0 : 1;
}
