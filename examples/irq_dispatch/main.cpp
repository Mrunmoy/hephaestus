// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/periph_irq.hpp"

int main()
{
    if (hephaestus::hal::periph_irq_dispatch(0U))
    {
        return 0;
    }
    return 0;
}
