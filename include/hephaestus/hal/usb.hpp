// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb.hpp
/// @brief USB device controller.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Device event reported to the application.
// ── types ────────────────────────────────────────────────────
enum class usb_device_event : std::uint8_t
{
    none = 0,
    reset,
    enumerated,
    suspend,
    resume,
    sof,
};

/// @brief USB device configuration.
struct usb_device_config
{
    std::uint16_t rx_fifo_words = 128;
    std::uint16_t ep0_tx_fifo_words = 64;
    bool sof_interrupt = false;
    /// @brief When true (default), the PHY uses VBUS sensing before connecting D+. Set false only
    /// for boards that do not wire OTG_FS_VBUS.
    bool vbus_sensing = true;
};

/// @brief 0 is PS USB0. 1 is PS USB1. Call before usb_device_init. Targets that have one USB device
/// core ignore this.
/// @param index Descriptor or region index.
// ── probe ────────────────────────────────────────────────────
void usb_device_select_controller(std::uint32_t index);
/// @brief ULPI vendor/product id, or 0xFFFFFFFF when the PHY does not answer.
/// @return The PHY identifier.
[[nodiscard]] std::uint32_t usb_device_phy_id();
/// @brief OTGSC, plus the PHY function-control byte in bits 7:0 of the high half is not included.
/// Bit 8 is the ID pin (1 = B plug, device cable).
/// @return The OTG status register.
[[nodiscard]] std::uint32_t usb_device_otg_status();
/// @brief PHY IdPullup. Call when VBUS is present and OTGSC.ID still reads low.
void usb_device_arm_id_pullup();
/// @brief One ULPI PHY register, or 0xFF if the PHY does not answer.
/// @param addr Device address.
/// @return The PHY register value.
[[nodiscard]] std::uint8_t usb_device_phy_reg(std::uint8_t addr);
/// @brief How many SETUP packets have been read. Copies the latest 8 bytes.
/// @param out Result written on success.
/// @return The last setup packet word.
[[nodiscard]] std::uint32_t usb_device_last_setup(std::uint8_t out[8]);

/// @brief Initialize usb device.
/// @param config Peripheral configuration.
/// @return k_ok on success, or a negative error code.
// ── lifetime ─────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_device_init(const usb_device_config& config);
/// @brief UG585 OTGSC: bit 8 is 1 when ID is open (B-device). Bit 11 is VBUS. A host adapter
/// grounds ID, so both must be set before the pull-up is enabled.
/// @param otgsc OTG status and control bits.
/// @return True when it is peripheral.
[[nodiscard]] inline bool usb_device_plug_is_peripheral(std::uint32_t otgsc)
{
    constexpr std::uint32_t k_id_open = 1u << 8;
    constexpr std::uint32_t k_vbus = 1u << 11;
    return (otgsc & k_id_open) != 0u && (otgsc & k_vbus) != 0u;
}

/// @brief Start usb device.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_device_start();
/// @brief Stop usb device.
void usb_device_stop();
/// @brief Consume deferred bus events. Hardware servicing runs from OTG_FS_IRQHandler; this API
/// remains callable from a service thread for event delivery and fallback.
/// @param out_event Event written on success.
/// @return k_ok on success, or a negative error code.
// ── events ───────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_device_poll_event(usb_device_event* out_event);
/// @brief Drain the USB receive FIFO.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_device_process_rx_fifo();
/// @brief True after OTG speed enumeration (GINTSTS.ENUMDNE), not after SET_CONFIGURATION. Control
/// IN is legal only after that event also clears DCTL global IN NAK.
/// @return True when a device has enumerated.
[[nodiscard]] bool usb_device_enumerated();

/// @brief Bulk endpoint transfer. Receive up to max_len bytes from the bulk OUT endpoint. Callers
/// that need control-plane progress or Reset handling must call
/// usb_device_poll_event() separately so
/// they can observe usb_device_event values before receiving. Returns number of bytes received, or
/// negative error code.
/// @param buf Byte buffer.
/// @param max_len Buffer capacity in bytes.
// ── bulk ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t usb_device_bulk_receive(std::uint8_t* buf, std::uint16_t max_len);

/// @brief Transmit len bytes on the bulk IN endpoint. Returns number of bytes transmitted, or
/// negative error code.
/// @param buf Byte buffer.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len);

} // namespace hal
} // namespace hephaestus
