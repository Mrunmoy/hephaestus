// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Internal FLASH erase/program API (Phase 41a bootloader prerequisite).
//
// Chip-specific register drivers live under hal/src/<chip>/flash.cpp.
// ST Cube HAL is reference-only and is not linked.

#pragma once
/// @file flash.hpp
/// @brief Internal flash erase and program.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief One internal flash sector.
// ── types ────────────────────────────────────────────────────
struct flash_sector
{
    std::uint32_t index;
    std::uint32_t address;
    std::uint32_t size;
};

/// @brief Initialize flash.
/// @return k_ok on success, or a negative error code.
// ── program ──────────────────────────────────────────────────
[[nodiscard]] std::int32_t flash_init();
/// @brief Unlock flash.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t flash_unlock();
/// @brief Lock flash.
void flash_lock();

/// @brief Return the number of flash sectors.
/// @return The number of flash sectors.
[[nodiscard]] std::uint32_t flash_sector_count();
/// @brief Return the address and size of one sector.
/// @param index Descriptor or region index.
/// @return The sector address and size.
flash_sector flash_sector_info(std::uint32_t index);

/// @brief Erase one sector by index (see flash_sector_info).
/// @param index Descriptor or region index.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t flash_erase_sector(std::uint32_t index);

/// @brief Erase every sector overlapping [address, address + length).
/// @param address Byte address.
/// @param length Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t flash_erase_range(std::uint32_t address, std::uint32_t length);

/// @brief Program bytes. Alignment rules are chip-specific (H7: 32-byte flashword).
/// @param address Byte address.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t flash_program(std::uint32_t address, const void* data,
                                         std::uint32_t length);

/// @brief Dual-bank helpers (H7). F2/F4 return k_no_sys.
/// @param bank Bank number, 1 or 2.
// ── bank ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t flash_set_program_bank(std::uint32_t bank /* 1 or 2 */);
/// @brief Return the bank the chip boots from.
/// @param out_bank Bank written on success.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t flash_get_boot_bank(std::uint32_t* out_bank);

} // namespace hal
} // namespace hephaestus
