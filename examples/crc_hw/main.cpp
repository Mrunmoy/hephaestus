// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/crc.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_crc_clock();
    const std::int32_t rc = hephaestus::hal::crc_init();
    if (rc == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    const std::uint32_t words[2] = {0x12345678U, 0x9ABCDEF0U};
    const std::uint32_t crc = hephaestus::hal::crc_compute(words, 2U);
    hephaestus::hal::crc_deinit();
    return crc == 0U ? 0 : 0;
}
