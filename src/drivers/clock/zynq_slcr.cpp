// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::drivers
{
namespace
{
// UG585 §25.2 / B.28 SLCR register offsets and lock keys.
constexpr std::uint32_t k_slcr_lock = 0x004U;
constexpr std::uint32_t k_slcr_unlock = 0x008U;
constexpr std::uint32_t k_slcr_lock_key = 0x0000767BU;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0DU;

constexpr std::uint32_t k_aper_clk_ctrl = 0x12CU;
constexpr std::uint32_t k_uart_clk_ctrl = 0x154U;
constexpr std::uint32_t k_spi_clk_ctrl = 0x158U;
constexpr std::uint32_t k_wdt_clk_sel = 0x304U;

constexpr std::uint8_t k_aper_dma_bit = 0U;
constexpr std::uint8_t k_aper_usb0_bit = 2U;
constexpr std::uint8_t k_aper_usb1_bit = 3U;
constexpr std::uint8_t k_aper_gem0_bit = 6U;
constexpr std::uint8_t k_aper_gem1_bit = 7U;
constexpr std::uint8_t k_aper_sdio0_bit = 10U;
constexpr std::uint8_t k_aper_sdio1_bit = 11U;
constexpr std::uint8_t k_aper_spi0_bit = 14U;
constexpr std::uint8_t k_aper_spi1_bit = 15U;
constexpr std::uint8_t k_aper_i2c0_bit = 18U;
constexpr std::uint8_t k_aper_i2c1_bit = 19U;
constexpr std::uint8_t k_aper_uart0_bit = 20U;
constexpr std::uint8_t k_aper_uart1_bit = 21U;
constexpr std::uint8_t k_aper_gpio_bit = 22U;
constexpr std::uint8_t k_aper_lqspi_bit = 23U;
} // namespace

const zynq_slcr_descriptor k_zynq7000_slcr_desc{0xF8000000U, 650000000U, 100000000U};

zynq_slcr_clock_gate::zynq_slcr_clock_gate(const zynq_slcr_descriptor& desc, core::mmio_bus& bus,
                                           core::irq_guard_policy& irq_guard,
                                           const std::uint32_t* cpu_clk_hz,
                                           std::uint32_t uart_ref_hz) noexcept
    : m_desc(&desc)
    , m_bus(&bus)
    , m_irq_guard(&irq_guard)
    , m_cpu_clk_hz(cpu_clk_hz)
    , m_uart_ref_hz(uart_ref_hz)
{
}

bool zynq_slcr_clock_gate::resolve_aper_bit(std::uint32_t token, std::uint8_t& aper_bit,
                                            bool& needs_uart0_ref,
                                            bool& needs_uart1_ref) const noexcept
{
    needs_uart0_ref = false;
    needs_uart1_ref = false;

    const auto domain = static_cast<clock_domain_id>(token >> 8U);
    const std::uint8_t inst = static_cast<std::uint8_t>(token & 0xFFU);

    switch (domain)
    {
        case clock_domain_id::gpio: aper_bit = k_aper_gpio_bit; return true;

        case clock_domain_id::uart:
            if (inst == static_cast<std::uint8_t>(hal::uart_id::uart0) ||
                inst == static_cast<std::uint8_t>(hal::uart_id::usart1))
            {
                aper_bit = k_aper_uart0_bit;
                needs_uart0_ref = true;
                return true;
            }
            aper_bit = k_aper_uart1_bit;
            needs_uart1_ref = true;
            return true;

        case clock_domain_id::spi:
            if (inst == static_cast<std::uint8_t>(hal::spi_id::spi1))
            {
                aper_bit = k_aper_spi0_bit;
                return true;
            }
            if (inst == static_cast<std::uint8_t>(hal::spi_id::spi2))
            {
                aper_bit = k_aper_spi1_bit;
                return true;
            }
            return false;

        case clock_domain_id::i2c:
            if (inst == static_cast<std::uint8_t>(hal::i2c_id::i2c1))
            {
                aper_bit = k_aper_i2c0_bit;
                return true;
            }
            if (inst == static_cast<std::uint8_t>(hal::i2c_id::i2c2))
            {
                aper_bit = k_aper_i2c1_bit;
                return true;
            }
            return false;

        case clock_domain_id::dma: aper_bit = k_aper_dma_bit; return true;

        case clock_domain_id::usb:
            aper_bit = (inst == 1U) ? k_aper_usb1_bit : k_aper_usb0_bit;
            return true;

        case clock_domain_id::sdio:
            aper_bit = (inst == 1U) ? k_aper_sdio1_bit : k_aper_sdio0_bit;
            return true;

        case clock_domain_id::gem:
            aper_bit = (inst == 1U) ? k_aper_gem1_bit : k_aper_gem0_bit;
            return true;

        case clock_domain_id::qspi: aper_bit = k_aper_lqspi_bit; return true;

        default: return false;
    }
}

std::uint32_t zynq_slcr_clock_gate::cpu_1x_hz() const noexcept
{
    const std::uint32_t cpu = (m_cpu_clk_hz != nullptr && *m_cpu_clk_hz > 0U)
                                  ? *m_cpu_clk_hz
                                  : (m_desc != nullptr ? m_desc->default_cpu_hz : 650000000U);
    return cpu / 6U;
}

std::int32_t zynq_slcr_clock_gate::enable_peripheral(std::uint32_t token) noexcept
{
    if (m_desc == nullptr || m_bus == nullptr || m_irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    const auto domain = static_cast<clock_domain_id>(token >> 8U);
    if (domain == clock_domain_id::timer || domain == clock_domain_id::watchdog)
    {
        // TTC and SWDT use CPU_1x directly without APER_CLK_CTRL gate bits.
        return hal::error::k_ok;
    }

    std::uint8_t bit = 0U;
    bool u0 = false;
    bool u1 = false;
    if (!resolve_aper_bit(token, bit, u0, u1))
    {
        return hal::error::k_no_entry;
    }

    m_bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->write32(m_desc->base, k_slcr_unlock, k_slcr_unlock_key);
        m_bus->set_bits32(m_desc->base, k_aper_clk_ctrl, 1U << bit);
        if (u0)
        {
            m_bus->set_bits32(m_desc->base, k_uart_clk_ctrl, 1U << 0U);
        }
        if (u1)
        {
            m_bus->set_bits32(m_desc->base, k_uart_clk_ctrl, 1U << 1U);
        }
        m_bus->read_discard32(m_desc->base, k_aper_clk_ctrl);
        m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_slcr_clock_gate::disable_peripheral(std::uint32_t token) noexcept
{
    if (m_desc == nullptr || m_bus == nullptr || m_irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    const auto domain = static_cast<clock_domain_id>(token >> 8U);
    if (domain == clock_domain_id::timer || domain == clock_domain_id::watchdog)
    {
        return hal::error::k_ok;
    }

    std::uint8_t bit = 0U;
    bool u0 = false;
    bool u1 = false;
    if (!resolve_aper_bit(token, bit, u0, u1))
    {
        return hal::error::k_no_entry;
    }

    m_bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->write32(m_desc->base, k_slcr_unlock, k_slcr_unlock_key);
        m_bus->clear_bits32(m_desc->base, k_aper_clk_ctrl, 1U << bit);
        if (u0)
        {
            m_bus->clear_bits32(m_desc->base, k_uart_clk_ctrl, 1U << 0U);
        }
        if (u1)
        {
            m_bus->clear_bits32(m_desc->base, k_uart_clk_ctrl, 1U << 1U);
        }
        m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::uint32_t zynq_slcr_clock_gate::peripheral_clock_hz(std::uint32_t token) const noexcept
{
    const auto domain = static_cast<clock_domain_id>(token >> 8U);
    if (domain == clock_domain_id::uart)
    {
        return m_uart_ref_hz;
    }
    if (domain == clock_domain_id::dma)
    {
        return cpu_1x_hz() * 2U; // CPU_2x
    }
    return cpu_1x_hz();
}

std::int32_t zynq_slcr_clock_gate::set_wdt_external_clock(bool external) noexcept
{
    if (m_desc == nullptr || m_bus == nullptr || m_irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->write32(m_desc->base, k_slcr_unlock, k_slcr_unlock_key);
        m_bus->write32(m_desc->base, k_wdt_clk_sel, external ? 1U : 0U);
        m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_slcr_clock_gate::configure_spi_ref_clock(std::uint8_t instance,
                                                           std::uint8_t divisor) noexcept
{
    if (m_desc == nullptr || m_bus == nullptr || m_irq_guard == nullptr || instance > 1U ||
        divisor == 0U || divisor > 63U)
    {
        return hal::error::k_invalid;
    }

    const std::uint32_t clkact_bit = 1U << instance;
    const std::uint32_t other_clkact = 1U << (1U - instance);
    const std::uint32_t div_mask = 0x3FU << 8U;

    m_bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->write32(m_desc->base, k_slcr_unlock, k_slcr_unlock_key);
        std::uint32_t clk = m_bus->read32(m_desc->base, k_spi_clk_ctrl);
        const std::uint32_t current_div = (clk >> 8U) & 0x3FU;
        // SPI0 and SPI1 share one divisor. Do not change it while the other
        // controller's CLKACT bit is set (UG585 §25.10.1).
        if ((clk & other_clkact) != 0U && current_div != divisor)
        {
            m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
            return hal::error::k_busy;
        }
        if ((clk & other_clkact) != 0U)
        {
            clk |= clkact_bit;
            m_bus->write32(m_desc->base, k_spi_clk_ctrl, clk);
        }
        else
        {
            clk &= ~clkact_bit;
            m_bus->write32(m_desc->base, k_spi_clk_ctrl, clk);
            clk = (clk & ~div_mask) | (static_cast<std::uint32_t>(divisor) << 8U);
            m_bus->write32(m_desc->base, k_spi_clk_ctrl, clk);
            clk |= clkact_bit;
            m_bus->write32(m_desc->base, k_spi_clk_ctrl, clk);
        }
        m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_slcr_clock_gate::pulse_reset(std::uint32_t rst_ctrl_offset,
                                               std::uint32_t mask) noexcept
{
    if (m_desc == nullptr || m_bus == nullptr || m_irq_guard == nullptr ||
        (rst_ctrl_offset & 0x3U) != 0U)
    {
        return hal::error::k_invalid;
    }

    m_bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->write32(m_desc->base, k_slcr_unlock, k_slcr_unlock_key);
        m_bus->set_bits32(m_desc->base, rst_ctrl_offset, mask);
        m_bus->clear_bits32(m_desc->base, rst_ctrl_offset, mask);
        m_bus->write32(m_desc->base, k_slcr_lock, k_slcr_lock_key);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

} // namespace hephaestus::drivers
