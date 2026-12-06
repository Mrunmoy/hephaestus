// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/flash_driver.hpp"

#include <cstring>

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_keyr1 = 0x04U;
constexpr std::uint32_t k_cr1 = 0x0CU;
constexpr std::uint32_t k_sr1 = 0x10U;
constexpr std::uint32_t k_ccr1 = 0x14U;
constexpr std::uint32_t k_optsr_cur = 0x1CU;
constexpr std::uint32_t k_keyr2 = 0x104U;
constexpr std::uint32_t k_cr2 = 0x10CU;
constexpr std::uint32_t k_sr2 = 0x110U;
constexpr std::uint32_t k_ccr2 = 0x114U;

constexpr std::uint32_t k_optsr_swap_bank = 1U << 31U;
constexpr std::uint32_t k_key1 = 0x45670123U;
constexpr std::uint32_t k_key2 = 0xCDEF89ABU;

constexpr std::uint32_t k_cr_lock = 1U << 0U;
constexpr std::uint32_t k_cr_pg = 1U << 1U;
constexpr std::uint32_t k_cr_ser = 1U << 2U;
constexpr std::uint32_t k_cr_start = 1U << 7U;
constexpr std::uint32_t k_cr_snb_shift = 8U;
constexpr std::uint32_t k_cr_psize_mask = 3U << 4U;
constexpr std::uint32_t k_cr_psize32 = 2U << 4U;

constexpr std::uint32_t k_sr_bsy = 1U << 0U;
constexpr std::uint32_t k_sr_qw = 1U << 2U;
constexpr std::uint32_t k_sr_eop = 1U << 16U;
constexpr std::uint32_t k_sr_errors = (1U << 17U) | (1U << 18U) | (1U << 19U) | (1U << 21U) |
                                      (1U << 22U) | (1U << 23U) | (1U << 24U) | (1U << 25U) |
                                      (1U << 26U);
constexpr std::uint32_t k_ccr_clear = k_sr_eop | k_sr_errors;
constexpr std::uint32_t k_flash_word_bytes = 32U;

struct h7_bank_regs
{
    std::uint32_t key;
    std::uint32_t cr;
    std::uint32_t sr;
    std::uint32_t ccr;
};

constexpr h7_bank_regs regs_for_bank(std::uint32_t bank) noexcept
{
    if (bank == 2U)
    {
        return {k_keyr2, k_cr2, k_sr2, k_ccr2};
    }
    return {k_keyr1, k_cr1, k_sr1, k_ccr1};
}
} // namespace

std::int32_t stm32_flash_h7::init() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_flash_h7::unlock() noexcept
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
    if ((m_env.bus->read32(m_desc.regs_base, k_cr1) & k_cr_lock) != 0U)
    {
        m_env.bus->write32(m_desc.regs_base, k_keyr1, k_key1);
        m_env.bus->write32(m_desc.regs_base, k_keyr1, k_key2);
    }
    if ((m_env.bus->read32(m_desc.regs_base, k_cr2) & k_cr_lock) != 0U)
    {
        m_env.bus->write32(m_desc.regs_base, k_keyr2, k_key1);
        m_env.bus->write32(m_desc.regs_base, k_keyr2, k_key2);
    }
    if (m_env.bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    if (((m_env.bus->read32(m_desc.regs_base, k_cr1) & k_cr_lock) != 0U) ||
        ((m_env.bus->read32(m_desc.regs_base, k_cr2) & k_cr_lock) != 0U))
    {
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

void stm32_flash_h7::lock() noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace || m_env.bus == nullptr)
    {
        return;
    }
    m_env.bus->set_bits32(m_desc.regs_base, k_cr1, k_cr_lock);
    m_env.bus->set_bits32(m_desc.regs_base, k_cr2, k_cr_lock);
}

std::uint32_t stm32_flash_h7::sector_count() const noexcept
{
    return m_desc.sectors_per_bank * 2U;
}

hal::flash_sector stm32_flash_h7::sector_info(std::uint32_t index) const noexcept
{
    hal::flash_sector sector{};
    sector.index = index;
    sector.size = m_desc.sector_bytes;
    if (index < m_desc.sectors_per_bank)
    {
        sector.address = m_desc.bank1_base + (index * m_desc.sector_bytes);
    }
    else if (index < (m_desc.sectors_per_bank * 2U))
    {
        sector.address =
            m_desc.bank2_base + ((index - m_desc.sectors_per_bank) * m_desc.sector_bytes);
    }
    return sector;
}

std::int32_t stm32_flash_h7::wait_idle(std::uint32_t sr_off, std::uint32_t ccr_off) noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.max_polls; ++i)
    {
        const std::uint32_t sr = m_env.bus->read32(m_desc.regs_base, sr_off);
        if (m_env.bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if ((sr & (k_sr_bsy | k_sr_qw)) == 0U)
        {
            if ((sr & k_sr_errors) != 0U)
            {
                m_env.bus->write32(m_desc.regs_base, ccr_off, k_ccr_clear);
                return hal::error::k_io;
            }
            if ((sr & k_sr_eop) != 0U)
            {
                m_env.bus->write32(m_desc.regs_base, ccr_off, k_ccr_clear);
            }
            return hal::error::k_ok;
        }
    }
    return hal::error::k_timed_out;
}

void stm32_flash_h7::invalidate_range_and_barrier(std::uintptr_t addr, std::size_t bytes) noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(addr, bytes);
        m_env.cache->data_sync_barrier();
        m_env.cache->data_memory_barrier();
    }
}

std::int32_t stm32_flash_h7::erase_sector(std::uint32_t index) noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_env.bus == nullptr || index >= (m_desc.sectors_per_bank * 2U))
    {
        return hal::error::k_invalid;
    }

    const std::uint32_t bank = (index < m_desc.sectors_per_bank) ? 1U : 2U;
    const std::uint32_t local =
        (index < m_desc.sectors_per_bank) ? index : (index - m_desc.sectors_per_bank);
    const h7_bank_regs regs = regs_for_bank(bank);
    const hal::flash_sector sec = sector_info(index);

    m_env.bus->clear_bus_fault();
    m_env.bus->write32(m_desc.regs_base, regs.ccr, k_ccr_clear);
    const std::int32_t pre_rc = wait_idle(regs.sr, regs.ccr);
    if (pre_rc != hal::error::k_ok)
    {
        return pre_rc;
    }

    std::uint32_t cr = m_env.bus->read32(m_desc.regs_base, regs.cr);
    cr &= ~((0x7U << k_cr_snb_shift) | k_cr_ser | k_cr_pg | k_cr_psize_mask | k_cr_start);
    cr |= k_cr_ser | k_cr_psize32 | (local << k_cr_snb_shift) | k_cr_start;
    m_env.bus->write32(m_desc.regs_base, regs.cr, cr);

    const std::int32_t wait_rc = wait_idle(regs.sr, regs.ccr);
    m_env.bus->clear_bits32(m_desc.regs_base, regs.cr,
                            k_cr_ser | (0x7U << k_cr_snb_shift) | k_cr_start);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }

    invalidate_range_and_barrier(static_cast<std::uintptr_t>(sec.address), sec.size);
    return hal::error::k_ok;
}

std::int32_t stm32_flash_h7::erase_range(std::uint32_t address, std::uint32_t length) noexcept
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
    const std::uint32_t total = m_desc.sectors_per_bank * 2U;
    const std::uint32_t flash_end = m_desc.bank2_base + m_desc.bank_bytes - 1U;
    if (address < m_desc.bank1_base || end > flash_end)
    {
        return hal::error::k_invalid;
    }

    for (std::uint32_t i = 0U; i < total; ++i)
    {
        const hal::flash_sector sec = sector_info(i);
        const std::uint32_t s_end = sec.address + sec.size - 1U;
        if (s_end < address || sec.address > end)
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

std::int32_t stm32_flash_h7::program(std::uint32_t address, const void* data,
                                     std::uint32_t length) noexcept
{
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_env.bus == nullptr || data == nullptr || length == 0U ||
        (address % k_flash_word_bytes) != 0U || (length % k_flash_word_bytes) != 0U ||
        length > (0xFFFFFFFFU - address))
    {
        return hal::error::k_invalid;
    }

    std::uint32_t bank = 1U;
    if (address >= m_desc.bank2_base &&
        (address + length) <= (m_desc.bank2_base + m_desc.bank_bytes))
    {
        bank = 2U;
    }
    else if (address < m_desc.bank1_base ||
             (address + length) > (m_desc.bank1_base + m_desc.bank_bytes))
    {
        return hal::error::k_invalid;
    }

    const h7_bank_regs regs = regs_for_bank(bank);
    m_env.bus->clear_bus_fault();
    const auto* src = static_cast<const std::uint8_t*>(data);
    std::uint32_t remaining = length;
    std::uint32_t addr = address;

    while (remaining > 0U)
    {
        m_env.bus->write32(m_desc.regs_base, regs.ccr, k_ccr_clear);
        const std::int32_t pre_rc = wait_idle(regs.sr, regs.ccr);
        if (pre_rc != hal::error::k_ok)
        {
            return pre_rc;
        }

        m_env.bus->set_bits32(m_desc.regs_base, regs.cr, k_cr_pg);
        if (m_env.cache != nullptr)
        {
            m_env.cache->data_sync_barrier();
            m_env.cache->data_memory_barrier();
        }

        for (std::uint32_t w = 0U; w < (k_flash_word_bytes / 4U); ++w)
        {
            std::uint32_t word = 0U;
            std::memcpy(&word, src + (static_cast<std::size_t>(w) * 4U), 4U);
            m_env.bus->write32(static_cast<std::uintptr_t>(addr), w * 4U, word);
        }
        if (m_env.cache != nullptr)
        {
            m_env.cache->data_sync_barrier();
            m_env.cache->data_memory_barrier();
        }

        const std::int32_t post_rc = wait_idle(regs.sr, regs.ccr);
        m_env.bus->clear_bits32(m_desc.regs_base, regs.cr, k_cr_pg);
        if (post_rc != hal::error::k_ok)
        {
            return post_rc;
        }

        src += k_flash_word_bytes;
        addr += k_flash_word_bytes;
        remaining -= k_flash_word_bytes;
    }

    invalidate_range_and_barrier(static_cast<std::uintptr_t>(address), length);
    return hal::error::k_ok;
}

std::int32_t stm32_flash_h7::set_program_bank(std::uint32_t bank) noexcept
{
    if (bank != 1U && bank != 2U)
    {
        return hal::error::k_invalid;
    }
    m_program_bank = bank;
    return hal::error::k_ok;
}

std::int32_t stm32_flash_h7::get_boot_bank(std::uint32_t* out_bank) const noexcept
{
    if (out_bank == nullptr || m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t optsr = m_env.bus->read32(m_desc.regs_base, k_optsr_cur);
    if (m_env.bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    *out_bank = ((optsr & k_optsr_swap_bank) != 0U) ? 2U : 1U;
    return hal::error::k_ok;
}

} // namespace hephaestus::drivers
