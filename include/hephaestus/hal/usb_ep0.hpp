// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_ep0.hpp
/// @brief USB control endpoint 0.

// USB EP0 control transfer engine.
//
// Handles standard USB device requests: GET_DESCRIPTOR, SET_ADDRESS,
// SET_CONFIGURATION, GET_STATUS, GET_CONFIGURATION, GET_INTERFACE,
// SET_INTERFACE.  STALLs all unsupported requests.
//
// Thread safety: EP0 state is accessed by the USB IRQ and its owning service thread.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief USB setup packet.
// ── types ────────────────────────────────────────────────────
struct setup_packet
{
    std::uint8_t bm_request_type;
    std::uint8_t b_request;
    std::uint16_t w_value;
    std::uint16_t w_index;
    std::uint16_t w_length;
};

/// @brief Initialize EP0 state machine. Call after USB device init.
/// @return k_ok on success, or a negative error code.
// ── lifetime ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_ep0_init();

/// @brief When true, GET_DESCRIPTOR returns PID 0xA002 + bootloader product string. Default false
/// (application PID 0xA001). Call before usb_device_start().
/// @param enabled True to enable the feature.
void usb_ep0_set_bootloader_mode(bool enabled);
/// @brief Report whether endpoint 0 is in bootloader mode.
/// @return True while endpoint 0 is in bootloader mode.
[[nodiscard]] bool usb_ep0_bootloader_mode();

/// @brief Process a SETUP packet received on EP0. Returns k_ok on success, k_invalid for
/// unsupported requests (STALL sent).
/// @param setup Setup packet.
// ── setup ────────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_ep0_handle_setup(const setup_packet& setup);

/// @brief Send one EP0 IN data packet (for data stage of control transfers). Multi-packet control
/// transfers are not implemented yet; len must be <= EP0 max packet size.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
// ── data ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_ep0_send_data(const std::uint8_t* data, std::uint16_t len);

/// @brief Send a zero-length packet on EP0 IN (for status stage).
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_ep0_send_zlp();

/// @brief Poll EP0 IN transfer-complete handling. Applies deferred SET_ADDRESS after the status ZLP
/// has completed and arms status OUT after IN data.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_ep0_poll_in_complete();

/// @brief Service EP0 TX FIFO-empty and transfer-complete conditions from USB IRQ context.
void usb_ep0_handle_in_interrupt();

/// @brief Complete an EP0 OUT status stage and re-arm EP0 for the next SETUP.
/// @return k_ok on success, or a negative error code.
// ── status ───────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_ep0_handle_status_out();

/// @brief STALL both EP0 IN and OUT.
void usb_ep0_stall();

/// @brief Query whether EP0 is currently stalled.
/// @return True when it is stalled.
[[nodiscard]] bool usb_ep0_is_stalled();

/// @brief Reset EP0 state (called on USB bus reset).
void usb_ep0_reset();

/// @brief Query current configuration value (0 = unconfigured, 1 = configured).
/// @return The current configuration value.
// ── query ────────────────────────────────────────────────────
[[nodiscard]] std::uint8_t usb_ep0_get_configuration();

/// @brief Query the address last programmed by SET_ADDRESS.
/// @return The address deferred for the next control transfer.
[[nodiscard]] std::uint8_t usb_ep0_get_deferred_address();

} // namespace hal
} // namespace hephaestus
