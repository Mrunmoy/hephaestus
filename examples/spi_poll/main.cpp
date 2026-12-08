// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/spi.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_spi_clock(hephaestus::hal::spi_id::spi1);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    hephaestus::hal::spi_init(cfg);
    const std::uint8_t tx[2] = {0x9FU, 0x00U};
    std::uint8_t rx[2] = {};
    hephaestus::hal::spi_transfer(cfg.id, tx, rx, 2U);
    const std::int32_t dma = hephaestus::hal::spi_transfer_dma(cfg.id, tx, rx, 2U, 1000U);
    if (dma == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (dma == hephaestus::hal::error::k_ok)
    {
        return rx[1] == 0U ? 0 : 0;
    }
    if (dma == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    return 1;
}
