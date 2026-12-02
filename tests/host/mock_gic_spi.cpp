// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gic_spi.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void gic_ensure_ready()
{
    ++::hephaestus::test::g_gic_ensure_ready_count;
}

void gic_spi_enable(std::uint32_t irq, std::uint8_t priority)
{
    gic_ensure_ready();
    ::hephaestus::test::g_gic_spi_enable_calls.push_back({irq, priority});
}

void gic_spi_disable(std::uint32_t irq)
{
    ::hephaestus::test::g_gic_spi_disable_calls.push_back({irq});
}
} // namespace hal
} // namespace hephaestus
