// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/flash_driver.hpp"

#include <cstring>

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_keyr = 0x04U;
constexpr std::uint32_t k_sr = 0x0CU;
constexpr std::uint32_t k_cr = 0x10U;

constexpr std::uint32_t k_key1 = 0x45670123U;
constexpr std::uint32_t k_key2 = 0xCDEF89ABU;

constexpr std::uint32_t k_cr_pg = 1U << 0U;
constexpr std::uint32_t k_cr_ser = 1U << 1U;
constexpr std::uint32_t k_cr_strt = 1U << 16U;
constexpr std::uint32_t k_cr_lock = 1U << 31U;
constexpr std::uint32_t k_cr_psize_shift = 8U;
constexpr std::uint32_t k_cr_snb_shift = 3U;

constexpr std::uint32_t k_sr_eop = 1U << 0U;
constexpr std::uint32_t k_sr_bsy = 1U << 16U;

} // namespace

std::int32_t stm32_flash_v1::init() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_flash_v1::unlock() noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env.bus->clear_bus_fault();
    if ((m_env.bus->read32(m_desc.regs_base, k_cr) & k_cr_lock) != 0U)
    {
        m_env.bus->write32(m_desc.regs_base, k_keyr, k_key1);
        m_env.bus->write32(m_desc.regs_base, k_keyr, k_key2);
    }
    if (m_env.bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    if ((m_env.bus->read32(m_desc.regs_base, k_cr) & k_cr_lock) != 0U)
    {
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

void stm32_flash_v1::lock() noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace || m_env.bus == nullptr)
    {
        return;
    }
    m_env.bus->set_bits32(m_desc.regs_base, k_cr, k_cr_lock);
}

std::uint32_t stm32_flash_v1::sector_count() const noexcept
{
    return m_desc.sector_count;
}

hal::flash_sector stm32_flash_v1::sector_info(std::uint32_t index) const noexcept
{
    hal::flash_sector sector{};
    sector.index = index;
    if (index >= m_desc.sector_count || index >= m_desc.sector_sizes.size())
    {
        return sector;
    }
    std::uint32_t addr = m_desc.flash_start;
    for (std::uint32_t i = 0U; i < index; ++i)
    {
        addr += m_desc.sector_sizes[i];
    }
    sector.address = addr;
    sector.size = m_desc.sector_sizes[index];
    return sector;
}

std::int32_t stm32_flash_v1::wait_idle() noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.max_polls; ++i)
    {
        const std::uint32_t sr = m_env.bus->read32(m_desc.regs_base, k_sr);
        if (m_env.bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if ((sr & k_sr_bsy) == 0U)
        {
            if ((sr & m_desc.sr_error_mask) != 0U)
            {
                m_env.bus->write32(m_desc.regs_base, k_sr, m_desc.sr_error_mask | k_sr_eop);
                return hal::error::k_io;
            }
            return hal::error::k_ok;
        }
    }
    return hal::error::k_timed_out;
}

void stm32_flash_v1::flush_barriers() noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
        m_env.cache->data_memory_barrier();
    }
}

std::int32_t stm32_flash_v1::erase_sector(std::uint32_t index) noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_env.bus == nullptr || index >= m_desc.sector_count)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    const std::int32_t idle_rc = wait_idle();
    if (idle_rc != hal::error::k_ok)
    {
        return idle_rc;
    }

    std::uint32_t cr = m_env.bus->read32(m_desc.regs_base, k_cr);
    cr &= ~((0xFU << k_cr_snb_shift) | k_cr_ser | k_cr_pg | (3U << k_cr_psize_shift));
    cr |= k_cr_ser | (index << k_cr_snb_shift) | (2U << k_cr_psize_shift) | k_cr_strt;
    m_env.bus->write32(m_desc.regs_base, k_cr, cr);
    if (m_desc.dsb_after_write && m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }

    const std::int32_t wait_rc = wait_idle();
    m_env.bus->clear_bits32(m_desc.regs_base, k_cr,
                            k_cr_ser | (0xFU << k_cr_snb_shift) | k_cr_strt);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }
    m_env.bus->write32(m_desc.regs_base, k_sr, k_sr_eop);
    flush_barriers();
    if (m_desc.maintain_dcache && m_env.cache != nullptr)
    {
        const hal::flash_sector sector = sector_info(index);
        m_env.cache->invalidate_from_device(sector.address, sector.size);
        m_env.cache->data_sync_barrier();
    }
    return hal::error::k_ok;
}

std::int32_t stm32_flash_v1::erase_range(std::uint32_t address, std::uint32_t length) noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (length == 0U || (length - 1U) > (0xFFFFFFFFU - address))
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t end = address + length - 1U;
    const std::uint32_t flash_end = m_desc.flash_start + m_desc.total_bytes - 1U;
    if (address < m_desc.flash_start || end > flash_end)
    {
        return hal::error::k_invalid;
    }

    for (std::uint32_t i = 0U; i < m_desc.sector_count; ++i)
    {
        const hal::flash_sector sector = sector_info(i);
        const std::uint32_t s_end = sector.address + sector.size - 1U;
        if (s_end < address || sector.address > end)
        {
            continue;
        }
        const std::int32_t rc = erase_sector(i);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_flash_v1::program(std::uint32_t address, const void* data,
                                     std::uint32_t length) noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_env.bus == nullptr || data == nullptr || length == 0U || (address % 4U) != 0U ||
        (length % 4U) != 0U || length > (0xFFFFFFFFU - address))
    {
        return hal::error::k_invalid;
    }
    if (address < m_desc.flash_start ||
        (address + length) > (m_desc.flash_start + m_desc.total_bytes))
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    const auto* src = static_cast<const std::uint8_t*>(data);
    std::uint32_t remaining = length;
    std::uint32_t addr = address;

    while (remaining > 0U)
    {
        const std::int32_t pre_rc = wait_idle();
        if (pre_rc != hal::error::k_ok)
        {
            return pre_rc;
        }

        std::uint32_t cr = m_env.bus->read32(m_desc.regs_base, k_cr);
        cr &= ~((3U << k_cr_psize_shift) | k_cr_ser);
        cr |= k_cr_pg | (2U << k_cr_psize_shift);
        m_env.bus->write32(m_desc.regs_base, k_cr, cr);

        std::uint32_t word = 0U;
        std::memcpy(&word, src, 4U);
        m_env.bus->write32(static_cast<std::uintptr_t>(addr), 0U, word);
        if (m_desc.dsb_after_write && m_env.cache != nullptr)
        {
            m_env.cache->data_sync_barrier();
        }

        const std::int32_t post_rc = wait_idle();
        m_env.bus->clear_bits32(m_desc.regs_base, k_cr, k_cr_pg);
        if (post_rc != hal::error::k_ok)
        {
            return post_rc;
        }
        m_env.bus->write32(m_desc.regs_base, k_sr, k_sr_eop);
        src += 4U;
        addr += 4U;
        remaining -= 4U;
    }

    flush_barriers();
    if (m_desc.maintain_dcache && m_env.cache != nullptr)
    {
        // Flash lines are never dirty, so widening to whole lines cannot discard data. The
        // widening is required: by-address maintenance refuses partial lines and then does
        // nothing (cortex_m7_dcache_ops returns k_invalid).
        const std::uintptr_t line = m_env.cache->maintenance_line_bytes();
        const std::uintptr_t first = (static_cast<std::uintptr_t>(address) / line) * line;
        const std::uintptr_t last =
            ((static_cast<std::uintptr_t>(address) + length + line - 1U) / line) * line;
        m_env.cache->invalidate_from_device(first, static_cast<std::size_t>(last - first));
        m_env.cache->data_sync_barrier();
    }
    return hal::error::k_ok;
}

std::int32_t stm32_flash_v1::set_program_bank(std::uint32_t /* bank */) const noexcept
{
    return hal::error::k_no_sys;
}

std::int32_t stm32_flash_v1::get_boot_bank(std::uint32_t* out_bank) const noexcept
{
    if (out_bank == nullptr)
    {
        return hal::error::k_invalid;
    }
    *out_bank = 1U;
    return hal::error::k_no_sys;
}

} // namespace hephaestus::drivers
