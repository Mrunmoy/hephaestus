// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gic_spi.hpp"

namespace hephaestus
{
namespace hal
{
// ── control ──────────────────────────────────────────────────
void gic_ensure_ready() {}
void gic_spi_enable(std::uint32_t /* irq */, std::uint8_t /* priority */) {}
void gic_spi_disable(std::uint32_t /* irq */) {}
} // namespace hal
} // namespace hephaestus
