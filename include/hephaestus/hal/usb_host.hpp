// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_host.hpp
/// @brief USB host enumeration and mass storage.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief USB setup packet.
// ── types ────────────────────────────────────────────────────
struct usb_setup_packet
{
    std::uint8_t bm_request_type;
    std::uint8_t b_request;
    std::uint16_t w_value;
    std::uint16_t w_index;
    std::uint16_t w_length;
};

/// @brief Device addressed by the controller, with no class parsing.
struct usb_host_device_info
{
    std::uint8_t address;
    std::uint8_t configuration;
    std::uint16_t vendor_id;
    std::uint16_t product_id;
    std::uint16_t ep0_max_packet;
};

/// @brief Attached mass-storage device. Legacy class helper, not required to use the host.
struct usb_host_msc_info
{
    std::uint8_t address;
    std::uint8_t configuration;
    std::uint8_t interface;
    std::uint8_t bulk_out_ep;
    std::uint8_t bulk_in_ep;
    std::uint16_t bulk_out_max_packet;
    std::uint16_t bulk_in_max_packet;
    std::uint16_t ep0_max_packet;
};

/// @brief Initialize usb host.
/// @return k_ok on success, or a negative error code.
// ── lifetime ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_host_init();
/// @brief Stop usb host.
void usb_host_stop();
/// @brief Wait until a device connects.
/// @param timeout_ms Timeout in milliseconds.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_host_wait_device(std::uint32_t timeout_ms);
/// @brief Report whether a device is attached.
/// @return True when it is present.
[[nodiscard]] bool usb_host_device_present();
/// @brief Enumerate an attached mass-storage device.
/// @param info Card information written on success.
/// @return k_ok on success, or a negative error code.
// ── enumerate ────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_host_enumerate_msc(usb_host_msc_info* info);
/// @brief Send a control transfer.
/// @param setup Setup packet.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
// ── transfer ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_host_control(const usb_setup_packet& setup, void* data,
                                            std::uint16_t len);
/// @brief Send a bulk OUT transfer.
/// @param ep Endpoint address.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_host_bulk_out(std::uint8_t ep, const void* data, std::uint32_t len);
/// @brief Receive a bulk IN transfer.
/// @param ep Endpoint address.
/// @param data Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_host_bulk_in(std::uint8_t ep, void* data, std::uint32_t len);

/// @brief Debug: raw HPRT after host init (0 if host not ready).
/// @return The host port register.
// ── debug ────────────────────────────────────────────────────
[[nodiscard]] std::uint32_t usb_host_debug_hprt();
/// @brief Return the host channel interrupt bits.
/// @param ch Host channel.
/// @return The host channel interrupt register.
[[nodiscard]] std::uint32_t usb_host_debug_hcint(std::uint8_t ch);
/// @brief Return the host frame number.
/// @return The host frame number register.
[[nodiscard]] std::uint32_t usb_host_debug_hfnum();
} // namespace hal
} // namespace hephaestus
