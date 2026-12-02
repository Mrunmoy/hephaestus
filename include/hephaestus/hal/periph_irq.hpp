// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file periph_irq.hpp
/// @brief Enable and disable peripheral interrupts.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Claim a GIC SPI in PeripheralIrq_Handler. Return true if handled.
/// @param gic_id GIC interrupt id.
// ── handlers ─────────────────────────────────────────────────
[[nodiscard]] bool uart_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether the GEM owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool gem_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether SPI owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool spi_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether I2C owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool i2c_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether DMA owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool dma_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether USB owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool usb_irq_handler_by_gic_id(std::uint32_t gic_id);
/// @brief Report whether SDIO owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
[[nodiscard]] bool sdio_irq_handler_by_gic_id(std::uint32_t gic_id);

/// @brief Fan-out used by the kernel IRQ stub (order is fixed).
/// @param gic_id GIC interrupt id.
/// @return True on success.
// ── dispatch ─────────────────────────────────────────────────
[[nodiscard]] inline bool periph_irq_dispatch(std::uint32_t gic_id)
{
    bool handled = false;
    handled = uart_irq_handler_by_gic_id(gic_id) || handled;
    handled = gem_irq_handler_by_gic_id(gic_id) || handled;
    handled = spi_irq_handler_by_gic_id(gic_id) || handled;
    handled = i2c_irq_handler_by_gic_id(gic_id) || handled;
    handled = dma_irq_handler_by_gic_id(gic_id) || handled;
    handled = usb_irq_handler_by_gic_id(gic_id) || handled;
    handled = sdio_irq_handler_by_gic_id(gic_id) || handled;
    return handled;
}
} // namespace hal
} // namespace hephaestus
