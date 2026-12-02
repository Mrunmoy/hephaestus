// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_bulk.hpp
/// @brief USB bulk endpoint transfers.

// USB bulk endpoint API for data transfer on EP1 IN/OUT.
//
// Bulk endpoints are activated by SET_CONFIGURATION and used for
// channel-multiplexed data transfer.
//
// Thread safety: service-thread send/receive vs OTG ISR reset and
// SET_CONFIGURATION. Endpoint lifecycle, halt, rearm, TX FIFO load, and RX
// queue mutation run with IRQs masked so the ISR cannot deinit EP1 mid-send.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Initialize and activate a bulk endpoint pair (IN + OUT) for the given endpoint number.
/// Called when SET_CONFIGURATION is received.
/// @param ep_num Endpoint number.
/// @return k_ok on success, or a negative error code.
// ── lifetime ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_bulk_init(std::uint8_t ep_num);

/// @brief Deactivate a bulk endpoint pair.
/// @param ep_num Endpoint number.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_bulk_deinit(std::uint8_t ep_num);

/// @brief Restore the non-periodic TX FIFO map after a USB core reset.
void usb_bulk_reset_fifo_map();

/// @brief Send data on a bulk IN endpoint. len must fit in one full-speed bulk packet. Returns k_ok
/// on success, k_busy if a transfer is already in flight.
/// @param ep_num Endpoint number.
/// @param data Byte buffer.
/// @param len Number of bytes.
// ── transfer ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_bulk_send(std::uint8_t ep_num, const std::uint8_t* data,
                                         std::uint16_t len);

/// @brief Receive data from a bulk OUT endpoint. Packets larger than one full-speed bulk packet are
/// rejected. Returns k_ok and fills buf/out_len on success, k_no_data if nothing pending.
/// @param ep_num Endpoint number.
/// @param buf Byte buffer.
/// @param max_len Buffer capacity in bytes.
/// @param out_len Number of bytes written.
/// @return The number of bytes received, or a negative error code.
[[nodiscard]] std::int32_t usb_bulk_receive(std::uint8_t ep_num, std::uint8_t* buf,
                                            std::uint16_t max_len, std::uint16_t* out_len);

/// @brief Queue one OUT packet drained by the shared USB RX FIFO dispatcher.
/// @param ep_num Endpoint number.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t
usb_bulk_queue_received_packet(std::uint8_t ep_num, const std::uint8_t* data, std::uint16_t len);

/// @brief Re-arm one bulk OUT endpoint after a packet has been drained from RX FIFO.
/// @param ep_num Endpoint number.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_bulk_rearm_out(std::uint8_t ep_num);

/// @brief Endpoint-halt state used by EP0 GET_STATUS/CLEAR_FEATURE(ENDPOINT_HALT).
/// @param ep_num Endpoint number.
/// @param in_endpoint True for an IN endpoint.
/// @param halted True to stall the endpoint.
// ── halt ─────────────────────────────────────────────────────
void usb_bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted);
/// @brief Report whether the bulk endpoint is halted.
/// @param ep_num Endpoint number.
/// @param in_endpoint True for an IN endpoint.
/// @return True when it is halted.
[[nodiscard]] bool usb_bulk_is_halted(std::uint8_t ep_num, bool in_endpoint);
/// @brief Clear a bulk endpoint halt.
/// @param ep_num Endpoint number.
/// @param in_endpoint True for an IN endpoint.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint);

/// @brief Check whether the bulk IN endpoint TX FIFO is ready for new data.
/// @param ep_num Endpoint number.
/// @return True when it is ready.
[[nodiscard]] bool usb_bulk_tx_ready(std::uint8_t ep_num);

/// @brief Service EP1 IN (TXFE fill, XFRC/ITTXFE W1C). Called from OTG_FS_IRQHandler.
// ── interrupt ────────────────────────────────────────────────
void usb_bulk_handle_in_interrupt();

} // namespace hal
} // namespace hephaestus
