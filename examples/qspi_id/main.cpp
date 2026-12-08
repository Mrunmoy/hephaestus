// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/qspi_flash.hpp"

#include <cstdint>

int main()
{
    const std::int32_t init_rc = hephaestus::hal::qspi_init();
    if (init_rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    std::uint8_t id[3] = {};
    const std::int32_t rc = hephaestus::hal::qspi_read_id(id);
    return rc == hephaestus::hal::error::k_ok ? 0 : 1;
}
