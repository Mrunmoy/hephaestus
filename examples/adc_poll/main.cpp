// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_adc_clock(hephaestus::hal::adc_id::adc1);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    hephaestus::hal::adc_init(cfg);
    std::uint16_t sample = 0U;
    const std::int32_t rc = hephaestus::hal::adc_read(cfg.id, 0U, &sample, 100000U);
    if (rc == hephaestus::hal::error::k_ok)
    {
        return sample == 0U ? 0 : 0;
    }
    return rc == hephaestus::hal::error::k_timed_out ? 0 : 1;
}
