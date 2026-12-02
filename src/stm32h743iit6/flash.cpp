// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 internal FLASH driver (dual-bank, 128 KiB sectors, 256-bit words).
// Reference: RM0433 + Cube FW_H7 V1.13.0 stm32h7xx_hal_flash*.c (not linked).

#include "hephaestus/hal/flash.hpp"

#include "hephaestus/hal/error.hpp"

#include <cstring>

namespace
{
constexpr std::uint32_t k_flash_r_base = 0x52002000u;

constexpr std::uint32_t k_keyr1 = 0x04;
constexpr std::uint32_t k_cr1 = 0x0C;
constexpr std::uint32_t k_sr1 = 0x10;
constexpr std::uint32_t k_ccr1 = 0x14;
constexpr std::uint32_t k_optsr_cur = 0x1C;
constexpr std::uint32_t k_keyr2 = 0x104;
constexpr std::uint32_t k_cr2 = 0x10C;
constexpr std::uint32_t k_sr2 = 0x110;
constexpr std::uint32_t k_ccr2 = 0x114;

// FLASH_OPTSR_CUR.SWAP_BANK (RM0433): 0 = boot bank1 @ 0x08000000, 1 = swapped.
constexpr std::uint32_t k_optsr_swap_bank = 1u << 31;

std::uint32_t s_program_bank = 1u;

constexpr std::uint32_t k_key1 = 0x45670123u;
constexpr std::uint32_t k_key2 = 0xCDEF89ABu;

constexpr std::uint32_t k_cr_lock = 1u << 0;
constexpr std::uint32_t k_cr_pg = 1u << 1;
constexpr std::uint32_t k_cr_ser = 1u << 2;
constexpr std::uint32_t k_cr_start = 1u << 7;
constexpr std::uint32_t k_cr_snb_shift = 8;

constexpr std::uint32_t k_sr_bsy = 1u << 0;
constexpr std::uint32_t k_sr_qw = 1u << 2;
constexpr std::uint32_t k_sr_eop = 1u << 16;
constexpr std::uint32_t k_sr_errors = (1u << 17) | (1u << 18) | (1u << 19) | (1u << 21) |
                                      (1u << 22) | (1u << 23) | (1u << 24) | (1u << 25) |
                                      (1u << 26);
constexpr std::uint32_t k_ccr_clear = k_sr_eop | k_sr_errors;

// Sector erase can take ~1s; keep a multi-second busy poll at 400 MHz.
constexpr std::uint32_t k_wait_spins = 400000000u;

constexpr std::uint32_t k_bank1_base = 0x08000000u;
constexpr std::uint32_t k_bank2_base = 0x08100000u;
constexpr std::uint32_t k_sector_size = 0x00020000u; // 128 KiB
constexpr std::uint32_t k_sectors_per_bank = 8u;
constexpr std::uint32_t k_sector_count = 16u;
constexpr std::uint32_t k_flash_word_bytes = 32u; // 256-bit
constexpr std::uint32_t k_cr_psize_mask = 3u << 4;
constexpr std::uint32_t k_cr_psize32 = 2u << 4; // VRANGE 2.7-3.6V

volatile std::uint32_t& reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_flash_r_base + offset);
}

void clear_status(std::uint32_t ccr_off)
{
    reg(ccr_off) = k_ccr_clear;
}

bool wait_idle(std::uint32_t sr_off, std::uint32_t ccr_off)
{
    for (std::uint32_t i = 0; i < k_wait_spins; ++i)
    {
        const std::uint32_t sr = reg(sr_off);
        if ((sr & (k_sr_bsy | k_sr_qw)) == 0u)
        {
            if ((sr & k_sr_errors) != 0u)
            {
                clear_status(ccr_off);
                return false;
            }
            if ((sr & k_sr_eop) != 0u)
            {
                clear_status(ccr_off);
            }
            return true;
        }
    }
    return false;
}

void cortex_barrier()
{
    asm volatile("dsb sy" ::: "memory");
    asm volatile("isb sy" ::: "memory");
}

void bank_regs(std::uint32_t bank, std::uint32_t& key, std::uint32_t& cr, std::uint32_t& sr,
               std::uint32_t& ccr)
{
    if (bank == 2u)
    {
        key = k_keyr2;
        cr = k_cr2;
        sr = k_sr2;
        ccr = k_ccr2;
    }
    else
    {
        key = k_keyr1;
        cr = k_cr1;
        sr = k_sr1;
        ccr = k_ccr1;
    }
}

bool sector_to_bank_local(std::uint32_t index, std::uint32_t& bank, std::uint32_t& local)
{
    if (index >= k_sector_count)
    {
        return false;
    }
    if (index < k_sectors_per_bank)
    {
        bank = 1u;
        local = index;
    }
    else
    {
        bank = 2u;
        local = index - k_sectors_per_bank;
    }
    return true;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── program ──────────────────────────────────────────────────
std::int32_t flash_init()
{
    // Wait states / caches are programmed in system_init (kAcr unused here).
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_unlock()
{
    if ((reg(k_cr1) & k_cr_lock) != 0u)
    {
        reg(k_keyr1) = k_key1;
        reg(k_keyr1) = k_key2;
    }
    if ((reg(k_cr2) & k_cr_lock) != 0u)
    {
        reg(k_keyr2) = k_key1;
        reg(k_keyr2) = k_key2;
    }
    if (((reg(k_cr1) & k_cr_lock) != 0u) || ((reg(k_cr2) & k_cr_lock) != 0u))
    {
        return ::hephaestus::hal::error::k_io;
    }
    return ::hephaestus::hal::error::k_ok;
}

void flash_lock()
{
    reg(k_cr1) |= k_cr_lock;
    reg(k_cr2) |= k_cr_lock;
}

std::uint32_t flash_sector_count()
{
    return k_sector_count;
}

flash_sector flash_sector_info(std::uint32_t index)
{
    flash_sector s{};
    s.index = index;
    s.size = k_sector_size;
    if (index < k_sectors_per_bank)
    {
        s.address = k_bank1_base + index * k_sector_size;
    }
    else if (index < k_sector_count)
    {
        s.address = k_bank2_base + (index - k_sectors_per_bank) * k_sector_size;
    }
    return s;
}

std::int32_t flash_erase_sector(std::uint32_t index)
{
    // Bank register (CR1/CR2) is derived from the global sector index.
    std::uint32_t bank = 0;
    std::uint32_t local = 0;
    if (!sector_to_bank_local(index, bank, local))
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint32_t key_off = 0;
    std::uint32_t cr_off = 0;
    std::uint32_t sr_off = 0;
    std::uint32_t ccr_off = 0;
    bank_regs(bank, key_off, cr_off, sr_off, ccr_off);

    clear_status(ccr_off);
    if (!wait_idle(sr_off, ccr_off))
    {
        return ::hephaestus::hal::error::k_io;
    }

    std::uint32_t cr = reg(cr_off);
    cr &= ~((0x7u << k_cr_snb_shift) | k_cr_ser | k_cr_pg | k_cr_psize_mask | k_cr_start);
    cr |= k_cr_ser | k_cr_psize32 | (local << k_cr_snb_shift) | k_cr_start;
    reg(cr_off) = cr;

    if (!wait_idle(sr_off, ccr_off))
    {
        reg(cr_off) &= ~(k_cr_ser | (0x7u << k_cr_snb_shift) | k_cr_start);
        return ::hephaestus::hal::error::k_io;
    }

    reg(cr_off) &= ~(k_cr_ser | (0x7u << k_cr_snb_shift) | k_cr_start);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_erase_range(std::uint32_t address, std::uint32_t length)
{
    if (length == 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint32_t end = address + length - 1u;
    for (std::uint32_t i = 0; i < k_sector_count; ++i)
    {
        const flash_sector s = flash_sector_info(i);
        const std::uint32_t s_end = s.address + s.size - 1u;
        if (s_end < address || s.address > end)
        {
            continue;
        }
        const std::int32_t st = flash_erase_sector(i);
        if (st != ::hephaestus::hal::error::k_ok)
        {
            return st;
        }
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_program(std::uint32_t address, const void* data, std::uint32_t length)
{
    if (data == nullptr || length == 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if ((address % k_flash_word_bytes) != 0u || (length % k_flash_word_bytes) != 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    // Bank is derived from destination address; flash_set_program_bank is advisory only.
    std::uint32_t bank = 1u;
    if (address >= k_bank2_base && address < (k_bank2_base + 0x00100000u))
    {
        bank = 2u;
    }
    else if (address < k_bank1_base || address >= (k_bank1_base + 0x00100000u))
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint32_t key_off = 0;
    std::uint32_t cr_off = 0;
    std::uint32_t sr_off = 0;
    std::uint32_t ccr_off = 0;
    bank_regs(bank, key_off, cr_off, sr_off, ccr_off);

    const std::uint8_t* src = static_cast<const std::uint8_t*>(data);
    std::uint32_t remaining = length;
    std::uint32_t addr = address;

    while (remaining > 0u)
    {
        clear_status(ccr_off);
        if (!wait_idle(sr_off, ccr_off))
        {
            return ::hephaestus::hal::error::k_io;
        }

        reg(cr_off) |= k_cr_pg;
        cortex_barrier();

        volatile std::uint32_t* dst = reinterpret_cast<volatile std::uint32_t*>(addr);
        for (std::uint32_t w = 0; w < (k_flash_word_bytes / 4u); ++w)
        {
            std::uint32_t word = 0;
            std::memcpy(&word, src + w * 4u, 4u);
            dst[w] = word;
        }

        cortex_barrier();

        if (!wait_idle(sr_off, ccr_off))
        {
            reg(cr_off) &= ~k_cr_pg;
            return ::hephaestus::hal::error::k_io;
        }

        reg(cr_off) &= ~k_cr_pg;
        src += k_flash_word_bytes;
        addr += k_flash_word_bytes;
        remaining -= k_flash_word_bytes;
    }

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_set_program_bank(std::uint32_t bank)
{
    if (bank != 1u && bank != 2u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    // Advisory only: erase/program select CR1 vs CR2 from address/sector index.
    // Retained so callers (flash-smoke) can record intent for flash_get_boot_bank tests.
    s_program_bank = bank;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_get_boot_bank(std::uint32_t* out_bank)
{
    if (out_bank == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    // Read current option-byte mirror (no OPTCR unlock / program).
    const std::uint32_t optsr = reg(k_optsr_cur);
    *out_bank = ((optsr & k_optsr_swap_bank) != 0u) ? 2u : 1u;
    return ::hephaestus::hal::error::k_ok;
}

} // namespace hal
} // namespace hephaestus
