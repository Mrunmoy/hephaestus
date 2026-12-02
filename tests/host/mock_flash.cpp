// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock Flash implementation for host-side testing.
// Replaces hal/src/*/flash.cpp at link time.

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
std::int32_t flash_init()
{
    ++::hephaestus::test::g_flash_init_count;
    return ::hephaestus::test::g_flash_init_return_code;
}

std::int32_t flash_unlock()
{
    ++::hephaestus::test::g_flash_unlock_count;
    return ::hephaestus::test::g_flash_unlock_return_code;
}

void flash_lock()
{
    ++::hephaestus::test::g_flash_lock_count;
}

std::uint32_t flash_sector_count()
{
    return ::hephaestus::test::g_flash_sector_count;
}

flash_sector flash_sector_info(std::uint32_t index)
{
    flash_sector s{};
    s.index = index;
    s.size = 0x20000u;
    s.address = 0x08000000u + index * 0x20000u;
    return s;
}

std::int32_t flash_erase_sector(std::uint32_t index)
{
    ::hephaestus::test::g_flash_erase_sector_calls.push_back(index);
    return ::hephaestus::test::g_flash_erase_return_code;
}

std::int32_t flash_erase_range(std::uint32_t address, std::uint32_t length)
{
    if (length == 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint32_t end = address + length - 1u;
    for (std::uint32_t i = 0; i < ::hephaestus::test::g_flash_sector_count; ++i)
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
    ::hephaestus::test::g_flash_program_addresses.push_back(address);
    const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
    ::hephaestus::test::g_flash_program_bytes.insert(::hephaestus::test::g_flash_program_bytes.end(),
                                                  bytes, bytes + length);
    return ::hephaestus::test::g_flash_program_return_code;
}

std::int32_t flash_set_program_bank(std::uint32_t bank)
{
    if (bank != 1u && bank != 2u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    ::hephaestus::test::g_flash_set_program_bank_calls.push_back(bank);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flash_get_boot_bank(std::uint32_t* out_bank)
{
    if (out_bank == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    *out_bank = ::hephaestus::test::g_flash_boot_bank;
    return ::hephaestus::hal::error::k_ok;
}

} // namespace hal
} // namespace hephaestus
