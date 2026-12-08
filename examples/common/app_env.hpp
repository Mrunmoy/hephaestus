// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once

#include "hephaestus/core/platform_env.hpp"

class app_clock final : public hephaestus::core::clock_gate
{
public:
    [[nodiscard]] std::int32_t enable_peripheral(std::uint32_t) noexcept override
    {
        return hephaestus::hal::error::k_ok;
    }

    [[nodiscard]] std::int32_t disable_peripheral(std::uint32_t) noexcept override
    {
        return hephaestus::hal::error::k_ok;
    }

    [[nodiscard]] std::uint32_t peripheral_clock_hz(std::uint32_t) const noexcept override
    {
        return 0U;
    }
};

struct app_env
{
    hephaestus::core::direct_mmio_bus bus{};
    hephaestus::core::null_irq_guard guard{};
    hephaestus::core::null_irq_controller irqs{};
    app_clock clocks{};
    hephaestus::core::null_dma_cache_ops cache{};
    hephaestus::core::null_monotonic_clock clock{};
    hephaestus::core::environment env;

    app_env() noexcept
        : env{&bus, &guard, &irqs, &clocks, &cache, &clock}
    {
    }
};
