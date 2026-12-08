// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "app_env.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstdint>

int main()
{
    app_env platform;
    hephaestus::drivers::pl330_dma dma(hephaestus::drivers::k_zynq7000_pl330_desc, platform.env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.channel = hephaestus::hal::dma_channel::channel0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    const std::int32_t init_rc = dma.init(cfg);
    if (init_rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    alignas(32) std::uint32_t src[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    alignas(32) std::uint32_t dst[8] = {};
    const std::int32_t start_rc = dma.start_blocking(reinterpret_cast<std::uintptr_t>(src),
                                                     reinterpret_cast<std::uintptr_t>(dst), 8U,
                                                     nullptr, nullptr, 1000U, 100U);
    if (start_rc == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    const std::int32_t rel = dma.release_buffer();
    if (rel == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (rel != hephaestus::hal::error::k_ok && start_rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    if (rel != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    return dst[0] == src[0] ? 0 : 1;
}
