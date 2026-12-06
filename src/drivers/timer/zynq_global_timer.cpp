// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/timer_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// UG585 §8.1 / Cortex-A9 MPCore TRM §4.4 Global Timer registers.
// Free-running mode avoids EN247 AR47545 single-shot comparator double-IRQ erratum.
constexpr std::uint32_t k_counter_low = 0x00U;
constexpr std::uint32_t k_counter_high = 0x04U;
constexpr std::uint32_t k_control = 0x08U;
constexpr std::uint32_t k_timer_enable = 1U << 0U;
} // namespace

zynq_global_timer_driver::zynq_global_timer_driver(core::environment& env,
                                                   std::uintptr_t base) noexcept
    : m_env(&env)
    , m_base(base)
{
}

std::int32_t zynq_global_timer_driver::init(std::uint32_t periph_clk_hz) noexcept
{
    if (m_env == nullptr || m_env->bus == nullptr || m_env->irq_guard == nullptr ||
        periph_clk_hz < 1000000U)
    {
        return hal::error::k_invalid;
    }

    std::uint32_t presc = (periph_clk_hz / 1000000U) - 1U;
    if (presc > 255U)
    {
        presc = 255U;
    }
    m_presc_div = presc + 1U;
    m_periph_clk_hz = periph_clk_hz;
    m_exact_1mhz = (static_cast<std::uint64_t>(periph_clk_hz) ==
                    static_cast<std::uint64_t>(m_presc_div) * 1000000ULL);

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->write32(m_base, k_control, 0U);
        m_env->bus->write32(m_base, k_counter_low, 0U);
        m_env->bus->write32(m_base, k_counter_high, 0U);
        m_env->bus->write32(m_base, k_control, k_timer_enable | ((presc & 0xFFU) << 8U));
    }

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    m_ready = true;
    return hal::error::k_ok;
}

std::int32_t zynq_global_timer_driver::deinit() noexcept
{
    if (m_env == nullptr || m_env->bus == nullptr || m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->write32(m_base, k_control, 0U);
    }
    m_ready = false;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool zynq_global_timer_driver::is_ready() const noexcept
{
    return m_ready;
}

std::uint64_t zynq_global_timer_driver::ticks_to_us(std::uint64_t ticks) const noexcept
{
    if (m_exact_1mhz || m_periph_clk_hz == 0U)
    {
        return ticks;
    }
    const std::uint64_t num_us = static_cast<std::uint64_t>(m_presc_div) * 1000000ULL;
    const std::uint64_t den = static_cast<std::uint64_t>(m_periph_clk_hz);
    return ((ticks / den) * num_us) + (((ticks % den) * num_us) / den);
}

std::uint64_t zynq_global_timer_driver::now_us() noexcept
{
    if (!m_ready || m_env == nullptr || m_env->bus == nullptr)
    {
        return 0ULL;
    }

    // Cortex-A9 MPCore TRM §4.4.1 atomic 64-bit counter read: HI -> LO -> HI retry.
    for (std::uint32_t tries = 0U; tries < 8U; ++tries)
    {
        const std::uint32_t hi1 = m_env->bus->read32(m_base, k_counter_high);
        const std::uint32_t lo = m_env->bus->read32(m_base, k_counter_low);
        const std::uint32_t hi2 = m_env->bus->read32(m_base, k_counter_high);
        if (hi1 == hi2)
        {
            const std::uint64_t raw =
                (static_cast<std::uint64_t>(hi1) << 32U) | static_cast<std::uint64_t>(lo);
            return ticks_to_us(raw);
        }
    }
    const std::uint32_t hi = m_env->bus->read32(m_base, k_counter_high);
    const std::uint32_t lo = m_env->bus->read32(m_base, k_counter_low);
    const std::uint64_t raw =
        (static_cast<std::uint64_t>(hi) << 32U) | static_cast<std::uint64_t>(lo);
    return ticks_to_us(raw);
}

std::uint32_t zynq_global_timer_driver::now_us_32() noexcept
{
    return static_cast<std::uint32_t>(now_us());
}

void zynq_global_timer_driver::delay_us(std::uint32_t us) noexcept
{
    if (!m_ready || us == 0U)
    {
        return;
    }
    const std::uint64_t start = now_us();
    std::uint64_t polls = 0U;
    constexpr std::uint64_t k_max_stall = 100000000ULL;
    while ((now_us() - start) < static_cast<std::uint64_t>(us))
    {
        ++polls;
        if (polls >= k_max_stall)
        {
            break;
        }
    }
}

} // namespace hephaestus::drivers
