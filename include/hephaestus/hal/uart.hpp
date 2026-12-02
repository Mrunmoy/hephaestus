// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file uart.hpp
/// @brief UART transmit and receive.

#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus
{
namespace hal
{
// ── types ────────────────────────────────────────────────────
/// @brief UART instance.
enum class uart_id : std::uint8_t
{
    // Zynq PS UART0
    // Zynq PS UART0
    uart0 = 0, // Zynq PS UART0
    usart1 = 1,
    usart2 = 2,
    usart3 = 3,
    uart4 = 4,
    uart5 = 5,
    usart6 = 6
};

/// @brief UART configuration.
struct uart_config
{
    uart_id id;
    std::uint32_t baud_rate = 115200;
    std::uint8_t word_length = 8;
    std::uint8_t stop_bits = 1;
    bool parity_enable = false;
    /// @brief Cadence UART MR.CHMODE local loopback (Zynq). Ignored on STM32.
    bool local_loopback = false;
};

// ── transmit ─────────────────────────────────────────────────
/// @brief Initialize uart.
/// @param config Peripheral configuration.
void uart_init(const uart_config& config);
/// @brief Send one character.
/// @param id Peripheral instance.
/// @param c Character to send.
void uart_put_char(uart_id id, char c);
/// @brief Write uart.
/// @param id Peripheral instance.
/// @param data Byte buffer.
/// @param length Number of bytes.
void uart_write(uart_id id, const char* data, std::size_t length);
/// @brief Send a NUL-terminated string.
/// @param id Peripheral instance.
/// @param str NUL-terminated string.
void uart_write_string(uart_id id, const char* str);

// ── receive ──────────────────────────────────────────────────
/// @brief Receive: poll for a character (blocking).
/// @param id Peripheral instance.
/// @return The character.
char uart_get_char(uart_id id);

/// @brief Receive: try to read a character (non-blocking). Returns true if a character was
/// available.
/// @param id Peripheral instance.
/// @param c Character written on success.
/// @return True when a character was read.
[[nodiscard]] bool uart_try_get_char(uart_id id, char* c);

/// @brief Canonical status mapping for non-blocking RX polling.
/// @param has_char True when a character is waiting.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] constexpr std::int32_t uart_try_get_char_to_status(bool has_char)
{
    return has_char ? ::hephaestus::hal::error::k_ok : ::hephaestus::hal::error::k_again;
}

// ── interrupt ────────────────────────────────────────────────
/// @brief RX interrupt callback type. Called from ISR context when one or more bytes are available.
using uart_rx_notify_fn = void (*)(void* arg);

/// @brief Enable UART RX interrupt. Incoming bytes are buffered in a 64-byte ring buffer. notify_fn
/// is called from ISR context each time a byte arrives.
/// @param id Peripheral instance.
/// @param notify_fn Called when a byte is received.
/// @param arg Value passed to the callback.
void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg);

/// @brief Disable UART RX interrupt. Buffer contents are preserved.
/// @param id Peripheral instance.
void uart_rx_interrupt_disable(uart_id id);

/// @brief Return number of bytes currently in the RX ring buffer.
/// @param id Peripheral instance.
/// @return How many bytes are waiting in the receive buffer.
[[nodiscard]] std::uint8_t uart_rx_buffer_count(uart_id id);

} // namespace hal
} // namespace hephaestus
