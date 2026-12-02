// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file irq_adapter.hpp
/// @brief Execution-environment hooks for HAL critical sections and IRQ line arming.
///
/// Portable peripheral drivers must not program the GIC or assume they may
/// execute cpsid. Kernel/standalone libhal links the GIC adapter; user images
/// link the no-op adapter and arm lines only via irq_attach / irq_complete.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Disable IRQs (or no-op in user images). Returns a cookie for restore.
[[nodiscard]] std::uint32_t irq_adapter_disable();

/// @brief Restore IRQ mask state from irq_adapter_disable().
/// @param cookie Value returned by irq_adapter_disable().
void irq_adapter_restore(std::uint32_t cookie);

/// @brief Arm a shared peripheral interrupt line for this environment.
/// @param irq GIC SPI id (ignored by the user no-op adapter).
/// @param priority GIC priority (ignored by the user no-op adapter).
void irq_adapter_line_enable(std::uint32_t irq, std::uint8_t priority = 0xA0u);

/// @brief Disarm a shared peripheral interrupt line for this environment.
/// @param irq GIC SPI id (ignored by the user no-op adapter).
void irq_adapter_line_disable(std::uint32_t irq);
} // namespace hal
} // namespace hephaestus
