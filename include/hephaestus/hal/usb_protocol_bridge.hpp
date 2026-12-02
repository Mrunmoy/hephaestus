// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_protocol_bridge.hpp
/// @brief Iris-agnostic EP0 / SETUP mechanisms for an external Chapter 9 owner.
///
/// Implemented on STM32F407 OTG FS only. Other targets do not provide these
/// symbols. Keeps protocol policy out of the controller backend.

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_ep0.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Completion kinds reported while external protocol mode is enabled.
enum class usb_ep0_xfer_kind : std::uint8_t
{
    none = 0,
    in_complete,
    out_complete,
};

/// @brief One EP0 transfer completion for the external protocol owner.
struct usb_ep0_xfer_completion
{
    usb_ep0_xfer_kind kind = usb_ep0_xfer_kind::none;
    std::uint16_t actual_length = 0;
    bool cancelled = false;
};

/// @brief When true, legacy Chapter 9 and automatic status-stage policy are off.
/// SETUP and EP0 completions are delivered through the take_* APIs below.
void usb_ep0_set_external_protocol(bool enabled);

/// @brief Report whether external protocol mode is enabled.
[[nodiscard]] bool usb_ep0_external_protocol();

/// @brief Stash the device address. Applied when the next EP0 IN ZLP is armed.
void usb_ep0_defer_address(std::uint8_t address);

/// @brief Arm EP0 OUT for a control-read status ZLP (may overlap an active EP0 IN).
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_ep0_arm_status_out();

/// @brief Arm EP0 OUT to receive a control-write data stage into @p buffer.
/// @param buffer Destination; must remain valid until the matching OUT completion.
/// @param max_len Capacity in bytes (single packet, <= EP0 MPS).
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_ep0_arm_out_data(std::uint8_t* buffer, std::uint16_t max_len);

/// @brief Re-arm EP0 OUT for SETUP reception after a finished status stage.
void usb_ep0_arm_for_setup();

/// @brief Abort any in-flight EP0 IN and mark pending external transfers cancelled.
void usb_ep0_cancel_pending_transfers();

/// @brief Pop one EP0 transfer completion produced in external protocol mode.
/// @param out Completion written when available.
/// @return true when @p out was written.
[[nodiscard]] bool usb_ep0_take_xfer_completion(usb_ep0_xfer_completion* out);

/// @brief Pop a SETUP packet captured while external protocol mode is enabled.
/// @param out Setup written when available.
/// @return true when @p out was written.
[[nodiscard]] bool usb_device_take_pending_setup(setup_packet* out);

/// @brief Deliver one EP0 OUT data/status packet to the armed external transfer.
/// @param data Payload bytes (may be null when @p len is 0).
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t usb_ep0_push_out_data(const std::uint8_t* data, std::uint16_t len);

} // namespace hal
} // namespace hephaestus
