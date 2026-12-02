// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/periph_irq.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
bool uart_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("uart");
    return ::hephaestus::test::g_claim_uart;
}
bool gem_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("gem");
    return ::hephaestus::test::g_claim_gem;
}
bool spi_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("spi");
    return ::hephaestus::test::g_claim_spi;
}
bool i2c_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("i2c");
    return ::hephaestus::test::g_claim_i2c;
}
bool dma_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("dma");
    return ::hephaestus::test::g_claim_dma;
}
bool usb_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("usb");
    return ::hephaestus::test::g_claim_usb;
}
bool sdio_irq_handler_by_gic_id(std::uint32_t /* gic_id */)
{
    ::hephaestus::test::g_periph_irq_order.push_back("sdio");
    return ::hephaestus::test::g_claim_sdio;
}
} // namespace hal
} // namespace hephaestus
