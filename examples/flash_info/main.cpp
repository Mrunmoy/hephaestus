// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"

#include <cstdint>

int main()
{
    const std::int32_t rc = hephaestus::hal::flash_init();
    if (rc == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    const std::uint32_t sectors = hephaestus::hal::flash_sector_count();
    return sectors == 0U ? 1 : 0;
}
