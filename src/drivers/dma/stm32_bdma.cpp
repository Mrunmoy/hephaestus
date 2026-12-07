// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/cache.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §16.6. Channel x starts at 0x08 and strides 0x14.
constexpr std::uint32_t k_isr = 0x00U;
constexpr std::uint32_t k_ifcr = 0x04U;
constexpr std::uint32_t k_ch_base = 0x08U;
constexpr std::uint32_t k_ch_stride = 0x14U;
constexpr std::uint32_t k_ccr = 0x00U;
constexpr std::uint32_t k_cndtr = 0x04U;
constexpr std::uint32_t k_cpar = 0x08U;
constexpr std::uint32_t k_cmar = 0x0CU;

constexpr std::uint32_t k_ccr_en = 1U << 0U;
constexpr std::uint32_t k_ccr_tcie = 1U << 1U;
constexpr std::uint32_t k_ccr_teie = 1U << 3U;
constexpr std::uint32_t k_ccr_dir = 1U << 4U;
constexpr std::uint32_t k_ccr_pinc = 1U << 6U;
constexpr std::uint32_t k_ccr_minc = 1U << 7U;
constexpr std::uint32_t k_ccr_mem2mem = 1U << 14U;

constexpr std::uint32_t k_isr_tc = 1U << 1U;
constexpr std::uint32_t k_isr_te = 1U << 3U;
constexpr std::uint32_t k_flag_mask = 0xFU;

// RM0433 §2.3 / §16.1: BDMA masters only the D3 domain (SRAM4 and backup SRAM).
[[nodiscard]] bool d3_ram(std::uintptr_t addr, std::uint32_t bytes) noexcept
{
    if (bytes == 0U || addr > (UINTPTR_MAX - bytes))
    {
        return false;
    }
    const std::uintptr_t end = addr + bytes;
    const bool sram4 = addr >= 0x38000000U && end <= 0x38010000U;
    const bool backup = addr >= 0x38800000U && end <= 0x38801000U;
    return sram4 || backup;
}
} // namespace

std::int32_t stm32h7_bdma::disable_channel(std::uint8_t channel) noexcept
{
    const std::uint32_t off = k_ch_base + (static_cast<std::uint32_t>(channel) * k_ch_stride);
    const std::uint32_t flags = k_flag_mask << (static_cast<std::uint32_t>(channel) * 4U);
    m_env->bus->write32(k_base, off + k_ccr, 0U);
    // RM0433 §16.6.3: CNDTR, CPAR, and CMAR stay read-only while EN reads 1.
    // Clear IFCR only after EN drops. A TCIF that lands in the disable window
    // must not be left set for the next transfer.
    for (std::uint32_t i = 0U; i < 1000U; ++i)
    {
        if ((m_env->bus->read32(k_base, off + k_ccr) & k_ccr_en) == 0U)
        {
            m_env->bus->write32(k_base, k_ifcr, flags);
            return hal::error::k_ok;
        }
    }
    return hal::error::k_timed_out;
}

std::int32_t stm32h7_bdma::enable_clock() noexcept
{
    const std::int32_t clk = m_env->clocks->enable_peripheral(k_h7_bdma_clock_token);
    if (clk != hal::error::k_ok && clk != hal::error::k_no_entry)
    {
        return clk;
    }
    return hal::error::k_ok;
}

std::int32_t stm32h7_bdma::copy_m2m(std::uint8_t channel, std::uintptr_t src, std::uintptr_t dst,
                                    std::uint16_t bytes, std::uint32_t timeout_loops) noexcept
{
    if (m_env == nullptr || !m_env->is_complete() || channel >= k_channel_count || src == 0U ||
        dst == 0U || bytes == 0U || timeout_loops == 0U || !d3_ram(src, bytes) ||
        !d3_ram(dst, bytes))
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
    const std::int32_t clk = enable_clock();
    if (clk != hal::error::k_ok)
    {
        return clk;
    }

    const std::int32_t disabled = disable_channel(channel);
    if (disabled != hal::error::k_ok)
    {
        m_channel_held[channel] = true;
        return hal::error::k_device_owned;
    }

    // D-cache is not coherent with BDMA. Clean the source and drop stale destination lines
    // before the master runs, then invalidate the destination again in wait().
    m_env->cache->clean_for_device(src, bytes);
    m_env->cache->invalidate_from_device(dst, bytes);
    m_env->cache->data_sync_barrier();
    m_window[channel] = channel_window{dst, bytes, true};
    const std::uint32_t off = k_ch_base + (static_cast<std::uint32_t>(channel) * k_ch_stride);
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(k_dmamux2_base, static_cast<std::uint32_t>(channel) * 4U, 0U);
    // RM0433 §16.6.6: with DIR=1, CM0AR is the M2M source and CPAR is the destination.
    m_env->bus->write32(k_base, off + k_cndtr, bytes);
    m_env->bus->write32(k_base, off + k_cpar, static_cast<std::uint32_t>(dst));
    m_env->bus->write32(k_base, off + k_cmar, static_cast<std::uint32_t>(src));
    m_env->bus->write32(k_base, off + k_ccr,
                        k_ccr_mem2mem | k_ccr_minc | k_ccr_pinc | k_ccr_dir | k_ccr_tcie |
                            k_ccr_teie | k_ccr_en);
    if (m_env->bus->had_bus_fault())
    {
        if (disable_channel(channel) != hal::error::k_ok)
        {
            m_channel_held[channel] = true;
            return hal::error::k_device_owned;
        }
        m_window[channel] = channel_window{};
        return hal::error::k_io;
    }
    return wait(channel, timeout_loops);
}

std::int32_t stm32h7_bdma::arm(std::uint8_t channel, std::uint8_t request, std::uintptr_t periph,
                               std::uintptr_t mem, std::uint16_t count, bool to_periph,
                               bool memory_increment) noexcept
{
    if (m_env == nullptr || !m_env->is_complete() || channel >= k_channel_count || periph == 0U ||
        mem == 0U || count == 0U || request == 0U || !d3_ram(mem, count))
    {
        return hal::error::k_invalid;
    }
    if (m_channel_held[channel])
    {
        return hal::error::k_device_owned;
    }
    if (!range_owns_cache_lines(mem, count, m_env->cache->maintenance_line_bytes()))
    {
        return hal::error::k_invalid;
    }
    const std::int32_t clk = enable_clock();
    if (clk != hal::error::k_ok)
    {
        return clk;
    }

    const std::int32_t disabled = disable_channel(channel);
    if (disabled != hal::error::k_ok)
    {
        m_channel_held[channel] = true;
        return hal::error::k_device_owned;
    }
    const std::uint32_t off = k_ch_base + (static_cast<std::uint32_t>(channel) * k_ch_stride);
    std::uint32_t ccr = k_ccr_tcie | k_ccr_teie;
    if (to_periph)
    {
        ccr |= k_ccr_dir;
    }
    if (memory_increment)
    {
        ccr |= k_ccr_minc;
    }

    if (to_periph)
    {
        m_env->cache->clean_for_device(mem, count);
        m_window[channel] = channel_window{mem, count, false};
    }
    else
    {
        m_env->cache->invalidate_from_device(mem, count);
        m_window[channel] = channel_window{mem, count, true};
    }
    m_env->cache->data_sync_barrier();

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(k_dmamux2_base, static_cast<std::uint32_t>(channel) * 4U,
                        static_cast<std::uint32_t>(request) & 0x7FU);
    m_env->bus->write32(k_base, off + k_cndtr, count);
    m_env->bus->write32(k_base, off + k_cpar, static_cast<std::uint32_t>(periph));
    m_env->bus->write32(k_base, off + k_cmar, static_cast<std::uint32_t>(mem));
    m_env->bus->write32(k_base, off + k_ccr, ccr | k_ccr_en);
    if (m_env->bus->had_bus_fault())
    {
        if (disable_channel(channel) != hal::error::k_ok)
        {
            m_channel_held[channel] = true;
            return hal::error::k_device_owned;
        }
        m_window[channel] = channel_window{};
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::int32_t stm32h7_bdma::wait(std::uint8_t channel, std::uint32_t timeout_loops) noexcept
{
    if (m_env == nullptr || channel >= k_channel_count || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t shift = static_cast<std::uint32_t>(channel) * 4U;
    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        const std::uint32_t isr = m_env->bus->read32(k_base, k_isr);
        if ((isr & (k_isr_te << shift)) != 0U)
        {
            if (disable_channel(channel) != hal::error::k_ok)
            {
                m_channel_held[channel] = true;
                return hal::error::k_device_owned;
            }
            release_window(channel);
            return hal::error::k_io;
        }
        if ((isr & (k_isr_tc << shift)) != 0U)
        {
            if (disable_channel(channel) != hal::error::k_ok)
            {
                m_channel_held[channel] = true;
                return hal::error::k_device_owned;
            }
            release_window(channel);
            return hal::error::k_ok;
        }
    }
    if (disable_channel(channel) != hal::error::k_ok)
    {
        m_channel_held[channel] = true;
        return hal::error::k_device_owned;
    }
    release_window(channel);
    return hal::error::k_timed_out;
}

void stm32h7_bdma::release_window(std::uint8_t channel) noexcept
{
    channel_window window = m_window[channel];
    m_window[channel] = channel_window{};
    if (!window.invalidate_on_done || window.addr == 0U || window.bytes == 0U)
    {
        return;
    }
    m_env->cache->invalidate_from_device(window.addr, window.bytes);
    m_env->cache->data_sync_barrier();
}

std::int32_t stm32h7_bdma::stop(std::uint8_t channel) noexcept
{
    if (m_env == nullptr || channel >= k_channel_count)
    {
        return hal::error::k_invalid;
    }
    if (disable_channel(channel) != hal::error::k_ok)
    {
        m_channel_held[channel] = true;
        return hal::error::k_device_owned;
    }
    m_channel_held[channel] = false;
    m_window[channel] = channel_window{};
    return hal::error::k_ok;
}

} // namespace hephaestus::drivers
