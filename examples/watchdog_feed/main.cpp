// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/watchdog.hpp"

int main()
{
    hephaestus::hal::watchdog_config cfg{};
    cfg.prescaler = hephaestus::hal::watchdog_prescaler::div256;
    cfg.reload_value = 4095U;
    hephaestus::hal::watchdog_init(cfg);
    hephaestus::hal::watchdog_feed();
    return 0;
}
