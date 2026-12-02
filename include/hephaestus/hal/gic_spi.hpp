// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gic_spi.hpp
/// @brief Shared peripheral interrupt routing.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Bring up GIC distributor + CPU interface and unmask CPSR.I (once). Called automatically
/// from gic_spi_enable; safe to call from apps.
// ── control ──────────────────────────────────────────────────
void gic_ensure_ready();

/// @brief Program GIC distributor for a Shared Peripheral Interrupt (SPI). Zynq: ensures GIC ready,
/// targets CPU0. STM / host: mocks or no-op stubs.
/// @param irq Interrupt number.
/// @param priority Interrupt priority.
void gic_spi_enable(std::uint32_t irq, std::uint8_t priority = 0xA0u);
/// @brief Disable gic spi.
/// @param irq Interrupt number.
void gic_spi_disable(std::uint32_t irq);
} // namespace hal
} // namespace hephaestus
