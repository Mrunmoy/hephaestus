// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file spi.hpp
/// @brief SPI master and slave transfers.

#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief SPI controller.
// ── types ────────────────────────────────────────────────────
enum class spi_id : std::uint8_t
{
    spi1 = 0,
    spi2,
    spi3,
    /// H743 only (RM0433 §2.3). Other SoCs return k_invalid.
    spi4,
    spi5,
    spi6
};

/// @brief Clock polarity and phase.
enum class spi_mode : std::uint8_t
{
    // CPOL=0, CPHA=0
    // CPOL=0, CPHA=0
    mode0 = 0, // CPOL=0, CPHA=0
    mode1,     // CPOL=0, CPHA=1
    mode2,     // CPOL=1, CPHA=0
    mode3      // CPOL=1, CPHA=1
};

/// @brief Baud-rate prescaler.
enum class spi_baud_prescaler : std::uint8_t
{
    div2 = 0,
    div4 = 1,
    div8 = 2,
    div16 = 3,
    div32 = 4,
    div64 = 5,
    div128 = 6,
    div256 = 7
};

/// @brief Frame size.
enum class spi_data_size : std::uint8_t
{
    bits8 = 0,
    bits16 = 1
};

/// @brief Bit order.
enum class spi_bit_order : std::uint8_t
{
    msb_first = 0,
    lsb_first = 1
};

/// @brief Spi callback fn.
using spi_callback_fn = void (*)(void* arg);

/// @brief SPI controller configuration.
struct spi_config
{
    spi_id id;
    spi_mode mode = spi_mode::mode0;
    spi_baud_prescaler prescaler = spi_baud_prescaler::div8;
    spi_data_size data_size = spi_data_size::bits8;
    spi_bit_order bit_order = spi_bit_order::msb_first;
    bool master = true;
    bool software_nss = true;
};

/// @brief Initialize spi.
/// @param config Peripheral configuration.
// ── transfer ─────────────────────────────────────────────────
void spi_init(const spi_config& config);

/// @brief Full-duplex polled transfer. Sends tx_data and receives into rx_data.
/// Either buffer may be nullptr (send-only or receive-only).
/// @param id Peripheral instance.
/// @param tx_data Bytes to transmit.
/// @param rx_data Buffer for received bytes.
/// @param length Number of bytes.
void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                  std::size_t length);

/// @brief Convenience: transfer a single byte, return received byte.
/// @param id Peripheral instance.
/// @param tx_byte Byte to transmit.
/// @return The byte read during the transfer.
[[nodiscard]] std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte);

/// @brief Interrupt-driven async transfer. Calls callback when complete. Invalid ID: invokes
/// callback immediately (prevents caller deadlock). Zero length: no-op, callback is NOT invoked.
/// @param id Peripheral instance.
/// @param tx_data Bytes to transmit.
/// @param rx_data Buffer for received bytes.
/// @param length Number of bytes.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg);

/// @brief DMA-driven full-duplex transfer with bounded timeout. Returns global status code (k_ok /
/// k_invalid / k_no_sys / k_timed_out).
/// @param id Peripheral instance.
/// @param tx_data Bytes to transmit.
/// @param rx_data Buffer for received bytes.
/// @param length Number of bytes.
/// @param timeout_loops Poll iterations before timeout.
// ── dma ──────────────────────────────────────────────────────
[[nodiscard]] std::int32_t spi_transfer_dma(spi_id id, const std::uint8_t* tx_data,
                                            std::uint8_t* rx_data, std::size_t length,
                                            std::uint32_t timeout_loops);

/// @brief Canonical status mapping for transfer request validation.
/// @param accepted True when the transfer was queued.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] constexpr std::int32_t spi_transfer_request_to_status(bool accepted)
{
    return accepted ? ::hephaestus::hal::error::k_ok : ::hephaestus::hal::error::k_invalid;
}

/// @brief Slave RX callback: called in ISR context with each received byte.
// ── slave ────────────────────────────────────────────────────
using spi_slave_rx_callback_fn = void (*)(void* arg, std::uint8_t rx_byte);

/// @brief Enable SPI slave RXNE interrupt. Callback fires for each received byte.
/// @param id Peripheral instance.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg);

/// @brief Disable SPI slave RXNE interrupt.
/// @param id Peripheral instance.
void spi_slave_rx_interrupt_disable(spi_id id);

/// @brief Pre-load a byte into DR for the slave's next TX (response to master).
/// @param id Peripheral instance.
/// @param value Output value.
void spi_slave_set_tx_byte(spi_id id, std::uint8_t value);

} // namespace hal
} // namespace hephaestus
