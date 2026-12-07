// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/mdma_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §14.5. Channel x register block.
constexpr std::uint32_t k_ch_stride = 0x40U;
constexpr std::uint32_t k_isr = 0x40U;
constexpr std::uint32_t k_ifcr = 0x44U;
constexpr std::uint32_t k_cr = 0x4CU;
constexpr std::uint32_t k_tcr = 0x50U;
constexpr std::uint32_t k_bndtr = 0x54U;
constexpr std::uint32_t k_sar = 0x58U;
constexpr std::uint32_t k_dar = 0x5CU;

constexpr std::uint32_t k_isr_teif = 1U << 0U;
constexpr std::uint32_t k_isr_ctcif = 1U << 1U;
constexpr std::uint32_t k_ifcr_clear = k_isr_teif | k_isr_ctcif;
constexpr std::uint32_t k_cr_en = 1U << 0U;
constexpr std::uint32_t k_cr_swrq = 1U << 16U;
// SINC/DINC = 10b: increment after each byte (RM0433 §14.5.8).
constexpr std::uint32_t k_tcr_inc_bytes = (2U << 0U) | (2U << 2U);
constexpr std::uint32_t k_bndt_max = 0x1FFFFU;
} // namespace

std::int32_t stm32h7_mdma::copy(std::uint8_t channel, std::uintptr_t src, std::uintptr_t dst,
                                std::uint32_t bytes, std::uint32_t timeout_loops) noexcept
{
    if (m_env == nullptr || !m_env->is_complete() || channel >= k_channel_count || src == 0U ||
        dst == 0U || bytes == 0U || bytes > k_bndt_max || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }
    if (m_channel_held[channel])
    {
        return hal::error::k_device_owned;
    }
    const std::size_t line = m_env->cache->maintenance_line_bytes();
    if (!range_owns_cache_lines(src, bytes, line) || !range_owns_cache_lines(dst, bytes, line))
    {
        return hal::error::k_invalid;
    }
    const std::int32_t clk = m_env->clocks->enable_peripheral(k_h7_mdma_clock_token);
    if (clk != hal::error::k_ok && clk != hal::error::k_no_entry)
    {
        return clk;
    }

    const std::uint32_t off = static_cast<std::uint32_t>(channel) * k_ch_stride;
    m_env->bus->clear_bus_fault();
    // RM0433 §14.5.2: CTCIF/TEIF stay set until CxIFCR. Clear them only after EN
    // has dropped, inside quiesce(). Do that before touching the caller's buffer.
    const std::int32_t idle = quiesce(off);
    if (idle != hal::error::k_ok)
    {
        return idle;
    }
    m_env->cache->clean_for_device(src, bytes);
    m_env->cache->invalidate_from_device(dst, bytes);
    m_env->cache->data_sync_barrier();
    m_env->bus->write32(k_base, off + k_tcr, k_tcr_inc_bytes);
    m_env->bus->write32(k_base, off + k_bndtr, bytes);
    m_env->bus->write32(k_base, off + k_sar, static_cast<std::uint32_t>(src));
    m_env->bus->write32(k_base, off + k_dar, static_cast<std::uint32_t>(dst));
    m_env->bus->write32(k_base, off + k_cr, k_cr_en);
    m_env->bus->write32(k_base, off + k_cr, k_cr_en | k_cr_swrq);
    if (m_env->bus->had_bus_fault())
    {
        const std::int32_t stopped = quiesce(off);
        return stopped == hal::error::k_ok ? hal::error::k_io : stopped;
    }

    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        const std::uint32_t isr = m_env->bus->read32(k_base, off + k_isr);
        if ((isr & k_isr_teif) != 0U)
        {
            const std::int32_t stopped = quiesce(off);
            return stopped == hal::error::k_ok ? hal::error::k_io : stopped;
        }
        if ((isr & k_isr_ctcif) != 0U)
        {
            const std::int32_t stopped = quiesce(off);
            if (stopped != hal::error::k_ok)
            {
                return stopped;
            }
            m_env->cache->invalidate_from_device(dst, bytes);
            m_env->cache->data_sync_barrier();
            return hal::error::k_ok;
        }
    }
    const std::int32_t stopped = quiesce(off);
    if (stopped != hal::error::k_ok)
    {
        return stopped;
    }
    m_env->cache->invalidate_from_device(dst, bytes);
    m_env->cache->data_sync_barrier();
    return hal::error::k_timed_out;
}

std::int32_t stm32h7_mdma::quiesce(std::uint32_t channel_off) noexcept
{
    m_env->bus->write32(k_base, channel_off + k_cr, 0U);
    for (std::uint32_t i = 0U; i < 1000U; ++i)
    {
        if ((m_env->bus->read32(k_base, channel_off + k_cr) & k_cr_en) == 0U)
        {
            m_env->bus->write32(k_base, channel_off + k_ifcr, k_ifcr_clear);
            return hal::error::k_ok;
        }
    }
    const std::uint32_t channel = channel_off / k_ch_stride;
    if (channel < k_channel_count)
    {
        m_channel_held[channel] = true;
    }
    return hal::error::k_device_owned;
}

std::int32_t stm32h7_mdma::release(std::uint8_t channel) noexcept
{
    if (m_env == nullptr || !m_env->is_complete() || channel >= k_channel_count)
    {
        return hal::error::k_invalid;
    }
    if (!m_channel_held[channel])
    {
        return hal::error::k_ok;
    }
    const std::int32_t rc = quiesce(static_cast<std::uint32_t>(channel) * k_ch_stride);
    if (rc == hal::error::k_ok)
    {
        m_channel_held[channel] = false;
    }
    return rc;
}

} // namespace hephaestus::drivers
