// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file qspi_flash.hpp
/// @brief Zynq QSPI flash read, erase, and program.

// Zynq PS QSPI linear/flash access (not STM NOR Flash API).

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Initialize qspi.
/// @return k_ok on success, or a negative error code.
// ── commands ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t qspi_init();
/// @brief Read the three-byte JEDEC id.
/// @param id Three-byte JEDEC id written on success.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t qspi_read_id(std::uint8_t id[3]);
/// @brief Read qspi.
/// @param addr Flash byte address.
/// @param buf Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t qspi_read(std::uint32_t addr, void* buf, std::uint32_t len);
/// @brief Erase one QSPI sector.
/// @param addr Flash byte address.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t qspi_erase_sector(std::uint32_t addr);
/// @brief Program one QSPI page.
/// @param addr Flash byte address.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t qspi_program_page(std::uint32_t addr, const void* data,
                                             std::uint32_t len);

} // namespace hal
} // namespace hephaestus
