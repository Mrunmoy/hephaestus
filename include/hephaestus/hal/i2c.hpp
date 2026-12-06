// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file i2c.hpp
/// @brief I2C master and slave transfers.

#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief I2C controller.
// ── types ────────────────────────────────────────────────────
enum class i2c_id : std::uint8_t
{
    i2c1 = 0,
    i2c2,
    i2c3,
    /// H743 only (RM0433 §2.3, APB4). Other SoCs return k_invalid.
    i2c4
};

/// @brief Bus speed.
enum class i2c_speed : std::uint8_t
{
    // 100 kHz
    // 100 kHz
    standard = 0, // 100 kHz
    fast = 1      // 400 kHz
};

/// @brief I2C transfer status.
enum class i2c_error : std::uint8_t
{
    ok = 0,
    nack,
    bus_error,
    arbitration_lost,
    timeout,
    invalid
};

/// @brief Map HAL-local I2C errors into global ms-os status codes.
/// @param err HAL status to convert.
/// @return k_ok on success, or a negative error code.
// ── status ───────────────────────────────────────────────────
[[nodiscard]] constexpr std::int32_t i2c_error_to_status(i2c_error err)
{
    switch (err)
    {
        case i2c_error::ok: return ::hephaestus::hal::error::k_ok;
        case i2c_error::nack: return ::hephaestus::hal::error::k_no_ack;
        case i2c_error::bus_error: return ::hephaestus::hal::error::k_io;
        case i2c_error::arbitration_lost: return ::hephaestus::hal::error::k_busy;
        case i2c_error::timeout: return ::hephaestus::hal::error::k_timed_out;
        case i2c_error::invalid:
        default: return ::hephaestus::hal::error::k_invalid;
    }
}

/// @brief I2c callback fn.
using i2c_callback_fn = void (*)(void* arg, i2c_error error);

/// @brief I2C controller configuration.
struct i2c_config
{
    i2c_id id;
    i2c_speed speed = i2c_speed::standard;
    bool analog_filter = true;
    std::uint8_t digital_filter_coeff = 0;
};

/// @brief Initialize i2c.
/// @param config Peripheral configuration.
// ── master ───────────────────────────────────────────────────
void i2c_init(const i2c_config& config);

/// @brief Polled write: send data to slave at addr (7-bit). Returns error code.
/// @param id Peripheral instance.
/// @param addr 7-bit device address.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @return i2c_error::ok on success.
[[nodiscard]] i2c_error i2c_write(i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                  std::size_t length);

/// @brief Polled read: receive data from slave at addr (7-bit). Returns error code.
/// @param id Peripheral instance.
/// @param addr 7-bit device address.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @return i2c_error::ok on success.
[[nodiscard]] i2c_error i2c_read(i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                 std::size_t length);

/// @brief Polled write-then-read (repeated start): write tx_data, then read into rx_data.
/// @param id Peripheral instance.
/// @param addr 7-bit device address.
/// @param tx_data Bytes to transmit.
/// @param tx_length Number of bytes to transmit.
/// @param rx_data Buffer for received bytes.
/// @param rx_length Number of bytes to receive.
/// @return The status. The ok value means success.
[[nodiscard]] i2c_error i2c_write_read(i2c_id id, std::uint8_t addr, const std::uint8_t* tx_data,
                                       std::size_t tx_length, std::uint8_t* rx_data,
                                       std::size_t rx_length);

/// @brief Interrupt-driven async write. Invalid ID or null data: invokes callback with
/// I2cError::Invalid. Zero length: no-op, callback is NOT invoked.
/// @param id Peripheral instance.
/// @param addr 7-bit device address.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
// ── async ────────────────────────────────────────────────────
void i2c_write_async(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length,
                     i2c_callback_fn callback, void* arg);

/// @brief Interrupt-driven async read. Invalid ID or null data: invokes callback with
/// I2cError::Invalid. Zero length: no-op, callback is NOT invoked.
/// @param id Peripheral instance.
/// @param addr 7-bit device address.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
void i2c_read_async(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length,
                    i2c_callback_fn callback, void* arg);

// ── slave ────────────────────────────────────────────────────

/// @brief Slave RX callback: called in ISR context when master write completes (STOP detected).
using i2c_slave_rx_callback_fn = void (*)(void* arg, const std::uint8_t* data, std::size_t length);

/// @brief Slave TX callback: called in ISR context when master requests a read (ADDR with R/W=1).
/// Fill data buffer, set *length. max_length is buffer capacity.
using i2c_slave_tx_callback_fn = void (*)(void* arg, std::uint8_t* data, std::size_t* length,
                                          std::size_t max_length);

/// @brief Init I2C in slave mode with 7-bit own address. Enables PE+ACK, does NOT enable interrupts
/// -- call i2cSlaveEnable() after init.
/// @param id Peripheral instance.
/// @param own_addr 7-bit own address.
/// @param rx_callback Called when a master write completes.
/// @param tx_callback Called when a master read starts.
/// @param arg Value passed to the callback.
void i2c_slave_init(i2c_id id, std::uint8_t own_addr, i2c_slave_rx_callback_fn rx_callback,
                    i2c_slave_tx_callback_fn tx_callback, void* arg);

/// @brief Enable slave event/error/buffer interrupts and NVIC.
/// @param id Peripheral instance.
void i2c_slave_enable(i2c_id id);

/// @brief Disable slave interrupts.
/// @param id Peripheral instance.
void i2c_slave_disable(i2c_id id);

} // namespace hal
} // namespace hephaestus
