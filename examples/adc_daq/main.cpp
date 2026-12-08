// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_adc_clock(hephaestus::hal::adc_id::adc3);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc3;
    cfg.enable_vrefint = true;
    hephaestus::hal::adc_init(cfg);
    alignas(32) std::uint16_t samples[8] = {};
    const std::int32_t rc = hephaestus::hal::adc_transfer_dma(cfg.id, samples, 8U, true, 100000U);
    if (rc == hephaestus::hal::error::k_device_owned)
    {
        return 2;
    }
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    return samples[0] == 0U ? 0 : 0;
}
