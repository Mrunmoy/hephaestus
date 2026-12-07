// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sdio.hpp
/// @brief SD card access over SDIO.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief SDIO status.
// ── types ────────────────────────────────────────────────────
enum class sdio_error : std::int32_t
{
    ok = 0,
    timeout = -1,
    crc_fail = -2,
    no_card = -3,
    unsupported = -4,
    write_error = -5,
    read_error = -6,
    bus_error = -7,
    /// The controller may still be writing the caller's buffer.
    device_owned = -8,
};

/// @brief Card capacity and block size.
struct sdio_card_info
{
    std::uint32_t rca;
    std::uint32_t block_count;
    std::uint32_t block_size;
    bool high_capacity;
};

/// @brief Initialize sdio.
/// @return The status. The ok value means success.
// ── blocks ───────────────────────────────────────────────────
[[nodiscard]] sdio_error sdio_init();
/// @brief Read one SDIO block.
/// @param block Block index.
/// @param buf Byte buffer.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sdio_read_block(std::uint32_t block, std::uint8_t* buf);
/// @brief Write one SDIO block.
/// @param block Block index.
/// @param buf Byte buffer.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sdio_write_block(std::uint32_t block, const std::uint8_t* buf);
/// @brief Read consecutive SDIO blocks.
/// @param block Block index.
/// @param buf Byte buffer.
/// @param count Number of blocks or transfers.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sdio_read_blocks(std::uint32_t block, std::uint8_t* buf,
                                          std::uint32_t count);
/// @brief Write consecutive SDIO blocks.
/// @param block Block index.
/// @param buf Byte buffer.
/// @param count Number of blocks or transfers.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sdio_write_blocks(std::uint32_t block, const std::uint8_t* buf,
                                           std::uint32_t count);
/// @brief Read the card capacity and block size.
/// @param info Card information written on success.
/// @return The status. The ok value means success.
[[nodiscard]] sdio_error sdio_get_card_info(sdio_card_info& info);
/// @brief Report whether a card is present.
/// @return True when it is card present.
[[nodiscard]] bool sdio_is_card_present();

/// @brief Polled or DMA transfer.
// ── mode ─────────────────────────────────────────────────────
enum class sdio_transfer_mode : std::uint8_t
{
    poll = 0,
    dma = 1,
};

/// @brief Select polled or DMA transfer.
/// @param mode Transfer mode.
void sdio_set_transfer_mode(sdio_transfer_mode mode);
/// @brief Return the current transfer mode.
/// @return The transfer mode in use.
sdio_transfer_mode sdio_get_transfer_mode();
/// @brief Return how often DMA fell back to polling.
/// @return How many transfers fell back from DMA.
[[nodiscard]] std::uint32_t sdio_dma_fallback_count();

} // namespace hal
} // namespace hephaestus
