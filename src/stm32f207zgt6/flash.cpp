// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F207 internal FLASH driver (variable sector sizes, word program).
// Reference: RM0033 + Cube FW_F2 flash HAL (not linked). Same sector map as F407 1 MiB.

#include "hephaestus/hal/flash.hpp"

#include "hephaestus/hal/error.hpp"

#include <cstring>

namespace
{
constexpr std::uint32_t k_flash_base = 0x40023C00u;

constexpr std::uint32_t k_keyr = 0x04;
constexpr std::uint32_t k_sr = 0x0C;
constexpr std::uint32_t k_cr = 0x10;

constexpr std::uint32_t k_key1 = 0x45670123u;
constexpr std::uint32_t k_key2 = 0xCDEF89ABu;

constexpr std::uint32_t k_cr_pg = 1u << 0;
constexpr std::uint32_t k_cr_ser = 1u << 1;
constexpr std::uint32_t k_cr_strt = 1u << 16;
constexpr std::uint32_t k_cr_lock = 1u << 31;
constexpr std::uint32_t k_cr_psize_shift = 8; // 10b = 32-bit
constexpr std::uint32_t k_cr_snb_shift = 3;

constexpr std::uint32_t k_sr_eop = 1u << 0;
constexpr std::uint32_t k_sr_bsy = 1u << 16;
constexpr std::uint32_t k_sr_errors = (1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5);

constexpr std::uint32_t k_flash_start = 0x08000000u;
constexpr std::uint32_t k_sector_count = 12u;

// F407 1 MiB: 4x16K, 1x64K, 7x128K
constexpr std::uint32_t k_sizes[k_sector_count] = {
    16u * 1024u,  16u * 1024u,  16u * 1024u,  16u * 1024u,  64u * 1024u,  128u * 1024u,
    128u * 1024u, 128u * 1024u, 128u * 1024u, 128u * 1024u, 128u * 1024u, 128u * 1024u,
};

volatile std::uint32_t& reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_flash_base + offset);
}

bool wait_idle()
{
    for (std::uint32_t i = 0; i < 200000000u; ++i)
    {
        const std::uint32_t sr = reg(k_sr);
        if ((sr & k_sr_bsy) == 0u)
        {
            if ((sr & k_sr_errors) != 0u)
            {
                reg(k_sr) = k_sr_errors | k_sr_eop;
                return false;
            }
            return true;
        }
    }
    return false;
}

std::uint32_t sector_address(std::uint32_t index)
{
    std::uint32_t addr = k_flash_start;
    for (std::uint32_t i = 0; i < index && i < k_sector_count; ++i)
    {
        addr += k_sizes[i];
    }
    return addr;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── program ──────────────────────────────────────────────────
std::int32_t flash_init()
{
    // Wait states / caches are programmed in system_init.
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_unlock()
{
    if ((reg(k_cr) & k_cr_lock) != 0u)
    {
        reg(k_keyr) = k_key1;
        reg(k_keyr) = k_key2;
    }
    if ((reg(k_cr) & k_cr_lock) != 0u)
    {
        return ::hephaestus::hal::error::k_io;
    }
    return ::hephaestus::hal::error::k_ok;
}

void flash_lock()
{
    reg(k_cr) |= k_cr_lock;
}

std::uint32_t flash_sector_count()
{
    return k_sector_count;
}

flash_sector flash_sector_info(std::uint32_t index)
{
    flash_sector s{};
    s.index = index;
    if (index < k_sector_count)
    {
        s.size = k_sizes[index];
        s.address = sector_address(index);
    }
    return s;
}

std::int32_t flash_erase_sector(std::uint32_t index)
{
    if (index >= k_sector_count)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!wait_idle())
    {
        return ::hephaestus::hal::error::k_io;
    }

    std::uint32_t cr = reg(k_cr);
    cr &= ~((0xFu << k_cr_snb_shift) | k_cr_ser | k_cr_pg | (3u << k_cr_psize_shift));
    cr |= k_cr_ser | (index << k_cr_snb_shift) | (2u << k_cr_psize_shift) | k_cr_strt;
    reg(k_cr) = cr;

    if (!wait_idle())
    {
        reg(k_cr) &= ~(k_cr_ser | (0xFu << k_cr_snb_shift) | k_cr_strt);
        return ::hephaestus::hal::error::k_io;
    }

    reg(k_sr) = k_sr_eop;
    reg(k_cr) &= ~(k_cr_ser | (0xFu << k_cr_snb_shift) | k_cr_strt);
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
    if ((address % 4u) != 0u || (length % 4u) != 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (address < k_flash_start || (address + length) > (k_flash_start + 1024u * 1024u))
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const std::uint8_t* src = static_cast<const std::uint8_t*>(data);
    std::uint32_t remaining = length;
    std::uint32_t addr = address;

    while (remaining > 0u)
    {
        if (!wait_idle())
        {
            return ::hephaestus::hal::error::k_io;
        }

        std::uint32_t cr = reg(k_cr);
        cr &= ~((3u << k_cr_psize_shift) | k_cr_ser);
        cr |= k_cr_pg | (2u << k_cr_psize_shift);
        reg(k_cr) = cr;

        std::uint32_t word = 0;
        std::memcpy(&word, src, 4u);
        *reinterpret_cast<volatile std::uint32_t*>(addr) = word;

        if (!wait_idle())
        {
            reg(k_cr) &= ~k_cr_pg;
            return ::hephaestus::hal::error::k_io;
        }

        reg(k_sr) = k_sr_eop;
        reg(k_cr) &= ~k_cr_pg;
        src += 4u;
        addr += 4u;
        remaining -= 4u;
    }

    return ::hephaestus::hal::error::k_ok;
}

// ── bank ─────────────────────────────────────────────────────
std::int32_t flash_set_program_bank(std::uint32_t /*bank*/)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t flash_get_boot_bank(std::uint32_t* out_bank)
{
    if (out_bank == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    *out_bank = 1u;
    return ::hephaestus::hal::error::k_no_sys;
}

} // namespace hal
} // namespace hephaestus
