// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rng.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_rng_clock();
    const std::int32_t rc = hephaestus::hal::rng_init();
    if (rc == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    std::uint32_t value = 0U;
    const std::int32_t read_rc = hephaestus::hal::rng_read(value);
    hephaestus::hal::rng_deinit();
    return read_rc == hephaestus::hal::error::k_ok ? 0 : 1;
}
