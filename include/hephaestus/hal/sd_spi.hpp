// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sd_spi.hpp
/// @brief SD card access over SPI.

// SPI-mode SD card HAL (SPI1 + GPIO CS on PA4 for STM32F4).
// Error and card-info types match the SDIO HAL so callers can share logic.

#include "hephaestus/hal/sdio.hpp"

namespace hephaestus
{
namespace hal
{
/// @brief Initialize sd spi.
/// @return The status. The ok value means success.
// ── blocks ───────────────────────────────────────────────────
[[nodiscard]] sdio_error sd_spi_init();
/// @brief Read one block over SPI.
/// @param block Block index.
/// @param buf Byte buffer.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sd_spi_read_block(std::uint32_t block, std::uint8_t* buf);
/// @brief Write one block over SPI.
/// @param block Block index.
/// @param buf Byte buffer.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sd_spi_write_block(std::uint32_t block, const std::uint8_t* buf);
/// @brief Read consecutive blocks over SPI.
/// @param block Block index.
/// @param buf Byte buffer.
/// @param count Number of blocks or transfers.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sd_spi_read_blocks(std::uint32_t block, std::uint8_t* buf,
                                            std::uint32_t count);
/// @brief Write consecutive blocks over SPI.
/// @param block Block index.
/// @param buf Byte buffer.
/// @param count Number of blocks or transfers.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sd_spi_write_blocks(std::uint32_t block, const std::uint8_t* buf,
                                             std::uint32_t count);
/// @brief Read the card capacity and block size.
/// @param info Card information written on success.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sd_spi_get_card_info(sdio_card_info& info);
/// @brief Report whether a card is present.
/// @return True when it is card present.
// ── query ────────────────────────────────────────────────────
[[nodiscard]] bool sd_spi_is_card_present();

/// @brief Debug: last R1 from CMD0 during sd_spi_init (0xFF = no response).
/// @return The last R1 response from CMD0.
// ── debug ────────────────────────────────────────────────────
[[nodiscard]] std::uint8_t sd_spi_debug_last_cmd0_r1();

} // namespace hal
} // namespace hephaestus
