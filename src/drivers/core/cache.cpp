// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"

#include <atomic>
#include <limits>

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_scb_ccr_offset = 0x14U;
constexpr std::uint32_t k_scb_ccr_dc_mask = 1U << 16U;
constexpr std::uint32_t k_dcimvac_offset = 0x0CU; // 0xE000EF5C - 0xE000EF50
constexpr std::uint32_t k_dccmvac_offset = 0x18U; // 0xE000EF68 - 0xE000EF50

[[nodiscard]] bool is_power_of_two(std::size_t v) noexcept
{
    return v != 0U && (v & (v - 1U)) == 0U;
}
} // namespace

std::int32_t align_cache_range(std::uintptr_t addr, std::size_t size, std::size_t line_bytes,
                               std::uintptr_t& out_start, std::uintptr_t& out_end) noexcept
{
    if (!is_power_of_two(line_bytes))
    {
        return hal::error::k_invalid;
    }

    if (size == 0U)
    {
        out_start = 0U;
        out_end = 0U;
        return hal::error::k_ok;
    }

    constexpr std::uintptr_t k_max_addr = std::numeric_limits<std::uintptr_t>::max();
    if (size > (k_max_addr - addr))
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t mask = static_cast<std::uintptr_t>(line_bytes) - 1U;
    const std::uintptr_t raw_end = addr + static_cast<std::uintptr_t>(size);
    if (raw_end > (k_max_addr - mask))
    {
        return hal::error::k_invalid;
    }

    out_start = addr & ~mask;
    out_end = (raw_end + mask) & ~mask;
    return hal::error::k_ok;
}

bool range_owns_cache_lines(std::uintptr_t addr, std::size_t size, std::size_t line_bytes) noexcept
{
    if (!is_power_of_two(line_bytes))
    {
        return false;
    }
    if (size == 0U)
    {
        return true;
    }
    constexpr std::uintptr_t k_max_addr = std::numeric_limits<std::uintptr_t>::max();
    if (size > (k_max_addr - addr))
    {
        return false;
    }
    const std::uintptr_t mask = static_cast<std::uintptr_t>(line_bytes) - 1U;
    return (addr & mask) == 0U && (static_cast<std::uintptr_t>(size) & mask) == 0U;
}

std::int32_t owned_maintenance_span(std::uintptr_t owner, std::size_t owner_size,
                                    std::uintptr_t addr, std::size_t size, std::size_t line_bytes,
                                    std::uintptr_t& out_addr, std::size_t& out_size) noexcept
{
    if (!is_power_of_two(line_bytes) || !range_owns_cache_lines(owner, owner_size, line_bytes))
    {
        return hal::error::k_invalid;
    }
    if (addr < owner || size > owner_size || (addr - owner) > (owner_size - size))
    {
        return hal::error::k_invalid;
    }
    if (line_bytes == 1U || size == 0U)
    {
        out_addr = addr;
        out_size = size;
        return hal::error::k_ok;
    }

    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;
    if (align_cache_range(addr, size, line_bytes, start, end) != hal::error::k_ok)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t owner_end = owner + static_cast<std::uintptr_t>(owner_size);
    if (start < owner || end > owner_end)
    {
        return hal::error::k_invalid;
    }
    out_addr = start;
    out_size = static_cast<std::size_t>(end - start);
    return hal::error::k_ok;
}

std::int32_t validate_privileged_cache_op(core::execution_domain domain, std::uintptr_t addr,
                                          std::size_t size, std::size_t line_bytes,
                                          std::uintptr_t& out_start,
                                          std::uintptr_t& out_end) noexcept
{
    if (domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    return align_cache_range(addr, size, line_bytes, out_start, out_end);
}

void cortex_m_barrier_cache_ops::clean_for_device(std::uintptr_t /* addr */,
                                                  std::size_t /* size */) noexcept
{
    data_sync_barrier();
}

void cortex_m_barrier_cache_ops::invalidate_from_device(std::uintptr_t /* addr */,
                                                        std::size_t /* size */) noexcept
{
    data_memory_barrier();
}

void cortex_m_barrier_cache_ops::data_memory_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

void cortex_m_barrier_cache_ops::data_sync_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

cortex_m7_dcache_ops::cortex_m7_dcache_ops(core::mmio_bus& bus, core::dma_cache_ops& barriers,
                                           core::execution_domain domain, std::uintptr_t scb_base,
                                           std::uintptr_t cache_base) noexcept
    : m_bus(&bus)
    , m_barriers(&barriers)
    , m_domain(domain)
    , m_scb_base(scb_base)
    , m_cache_base(cache_base)
{
}

bool cortex_m7_dcache_ops::is_dcache_enabled() const noexcept
{
    if (m_bus == nullptr)
    {
        return false;
    }
    const std::uint32_t ccr = m_bus->read32(m_scb_base, k_scb_ccr_offset);
    if (m_bus->had_bus_fault())
    {
        return false;
    }
    return (ccr & k_scb_ccr_dc_mask) != 0U;
}

std::int32_t cortex_m7_dcache_ops::last_status() const noexcept
{
    return m_last_status;
}

void cortex_m7_dcache_ops::maintain_range(std::uintptr_t addr, std::size_t size,
                                          std::uint32_t op_offset) noexcept
{
    if (m_bus == nullptr || m_barriers == nullptr)
    {
        m_last_status = hal::error::k_invalid;
        return;
    }

    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;
    const std::int32_t rc =
        validate_privileged_cache_op(m_domain, addr, size, k_line_bytes, start, end);
    if (rc != hal::error::k_ok)
    {
        m_last_status = rc;
        return;
    }

    if (size == 0U)
    {
        m_barriers->data_sync_barrier();
        m_last_status = hal::error::k_ok;
        return;
    }

    m_bus->clear_bus_fault();
    const std::uint32_t ccr = m_bus->read32(m_scb_base, k_scb_ccr_offset);
    if (m_bus->had_bus_fault())
    {
        m_last_status = hal::error::k_io;
        return;
    }

    if ((ccr & k_scb_ccr_dc_mask) != 0U)
    {
        // DCIMVAC/DCCMVAC operate on the whole line. A partial buffer would discard
        // or write back bytes the caller does not own.
        if (!range_owns_cache_lines(addr, size, k_line_bytes))
        {
            m_last_status = hal::error::k_invalid;
            return;
        }
        for (std::uintptr_t va = start; va < end; va += k_line_bytes)
        {
            m_bus->write32(m_cache_base, op_offset, static_cast<std::uint32_t>(va));
            if (m_bus->had_bus_fault())
            {
                m_last_status = hal::error::k_io;
                return;
            }
        }
    }

    m_barriers->data_sync_barrier();
    m_last_status = hal::error::k_ok;
}

std::size_t cortex_m7_dcache_ops::maintenance_line_bytes() const noexcept
{
    return is_dcache_enabled() ? k_line_bytes : 1U;
}

void cortex_m7_dcache_ops::clean_for_device(std::uintptr_t addr, std::size_t size) noexcept
{
    maintain_range(addr, size, k_dccmvac_offset);
}

void cortex_m7_dcache_ops::invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept
{
    maintain_range(addr, size, k_dcimvac_offset);
}

void cortex_m7_dcache_ops::data_memory_barrier() noexcept
{
    if (m_barriers != nullptr)
    {
        m_barriers->data_memory_barrier();
    }
}

void cortex_m7_dcache_ops::data_sync_barrier() noexcept
{
    if (m_barriers != nullptr)
    {
        m_barriers->data_sync_barrier();
    }
}

} // namespace hephaestus::drivers
