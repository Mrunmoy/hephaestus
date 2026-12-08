// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "app_env.hpp"
#include "board.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_dma_clock(hephaestus::hal::dma_controller::dma2);
    app_env platform;
    hephaestus::drivers::stm32_dma_v2 dma(board::dma_desc(), platform.env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream1;
    cfg.channel = hephaestus::hal::dma_channel::channel0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    cfg.peripheral_size = hephaestus::hal::dma_data_size::word;
    cfg.memory_size = hephaestus::hal::dma_data_size::word;
    cfg.peripheral_increment = true;
    cfg.memory_increment = true;
    const std::int32_t init_rc = dma.init_stream(cfg);
    if (init_rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    alignas(32) std::uint32_t src[8] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    alignas(32) std::uint32_t dst[8] = {};
    const std::int32_t start_rc =
        dma.start_transfer(cfg.controller, cfg.stream, reinterpret_cast<std::uintptr_t>(src),
                           reinterpret_cast<std::uintptr_t>(dst), 8U, nullptr, nullptr);
    if (start_rc == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    const std::int32_t rel = dma.release_stream(cfg.controller, cfg.stream);
    if (rel == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (rel != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    return dst[0] == src[0] ? 0 : 1;
}
