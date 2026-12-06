// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Bare-metal validation & soak suite for STM32F407ZGT6 (Pending-HW + QEMU + Renode).

#include "common/stm32_suite_common.hpp"

int main()
{
    return hephaestus::hw_test::run_stm32_suite("stm32f407", false, false);
}
