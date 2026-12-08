// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/usb.hpp"

int main()
{
    hephaestus::hal::rcc_enable_usb_fs_clock();
    hephaestus::hal::usb_device_config cfg{};
    const std::int32_t rc = hephaestus::hal::usb_device_init(cfg);
    if (rc == hephaestus::hal::error::k_no_sys)
    {
        return 0;
    }
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    hephaestus::hal::usb_device_stop();
    return 0;
}
