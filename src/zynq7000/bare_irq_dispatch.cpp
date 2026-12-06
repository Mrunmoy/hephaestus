// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// C side of the weak Cortex-A9 IRQ entry (bare_irq.s). Kernel builds override
// irq_handler with context_switch.s; this path is for HAL-only images.

#include "hephaestus/hal/periph_irq.hpp"

#include <cstdint>

extern "C" void ttc_irq_handler(std::uint32_t irq_id);

extern "C" void hephaestus_hal_irq_dispatch(std::uint32_t irq_id)
{
    // TTC0 = 42..44, TTC1 = 69..71 (UG585; matches context_switch.s).
    if ((irq_id >= 42u && irq_id <= 44u) || (irq_id >= 69u && irq_id <= 71u))
    {
        ttc_irq_handler(irq_id);
        return;
    }

    if (!::hephaestus::hal::periph_irq_dispatch(irq_id))
    {
        return;
    }
}
