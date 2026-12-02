// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 Flash stub (STM NOR-shaped API).
//
// Use ::hephaestus::hal::qspi* (qspi_flash.hpp / phase-45b) for PS QSPI flash. This STM-shaped
// Flash API remains k_no_sys on Zynq by design.

#include "hephaestus/hal/flash.hpp"

#include "hephaestus/hal/error.hpp"

namespace hephaestus
{
namespace hal
{
// ── program ──────────────────────────────────────────────────
std::int32_t flash_init()
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t flash_unlock()
{
    return ::hephaestus::hal::error::k_no_sys;
}

void flash_lock() {}

std::uint32_t flash_sector_count()
{
    return 0u;
}

flash_sector flash_sector_info(std::uint32_t /*index*/)
{
    return {};
}

std::int32_t flash_erase_sector(std::uint32_t /*index*/)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t flash_erase_range(std::uint32_t /*address*/, std::uint32_t /*length*/)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t flash_program(std::uint32_t /*address*/, const void* /*data*/,
                           std::uint32_t /*length*/)
{
    return ::hephaestus::hal::error::k_no_sys;
}

// ── bank ─────────────────────────────────────────────────────
std::int32_t flash_set_program_bank(std::uint32_t /*bank*/)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t flash_get_boot_bank(std::uint32_t* out_bank)
{
    if (out_bank != nullptr)
    {
        *out_bank = 0u;
    }
    return ::hephaestus::hal::error::k_no_sys;
}

} // namespace hal
} // namespace hephaestus
