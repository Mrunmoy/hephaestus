// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sd_host.hpp"

int main()
{
    const hephaestus::hal::sdio_error rc = hephaestus::hal::sdio_hw_bringup();
    if (rc == hephaestus::hal::sdio_error::ok || rc == hephaestus::hal::sdio_error::no_card ||
        rc == hephaestus::hal::sdio_error::timeout ||
        rc == hephaestus::hal::sdio_error::unsupported)
    {
        return 0;
    }
    if (rc == hephaestus::hal::sdio_error::device_owned)
    {
        return 2;
    }
    return 1;
}
