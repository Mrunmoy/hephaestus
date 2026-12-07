// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// C side of the weak Cortex-A9 IRQ entry (bare_irq.s). Kernel builds override
// irq_handler with context_switch.s; this path is for HAL-only images.

#include "hephaestus/hal/gic_spi.hpp"
#include "hephaestus/hal/periph_irq.hpp"

#include <cstdint>

// Weak defaults let a caller that never references a driver keep that driver
// out of the link. The real handler in each driver TU replaces these.
namespace hephaestus::hal
{
[[gnu::weak]] bool uart_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool gem_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool spi_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool i2c_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool dma_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool usb_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
[[gnu::weak]] bool sdio_irq_handler_by_gic_id(std::uint32_t)
{
    return false;
}
} // namespace hephaestus::hal

extern "C" [[gnu::weak]] void ttc_irq_handler(std::uint32_t) {}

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
        // Mask unclaimed level-sensitive GIC SPIs to prevent an IRQ storm when
        // a peripheral asserts an interrupt line with no armed handler.
        if (irq_id >= 32U && irq_id < 1020U)
        {
            ::hephaestus::hal::gic_spi_disable(irq_id);
        }
        return;
    }
}
