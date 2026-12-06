// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 USB2 OTG_FS EP0 & protocol bridge adapter delegating to drivers::dwc2_device.

#include "hephaestus/hal/usb_ep0.hpp"

#include "hephaestus/hal/usb_protocol_bridge.hpp"
#include "soc_env.hpp"

namespace hephaestus
{
namespace hal
{

std::int32_t usb_ep0_init()
{
    return soc::usb_device_driver().ep0_init();
}

void usb_ep0_set_bootloader_mode(bool enabled)
{
    soc::usb_device_driver().ep0_set_bootloader_mode(enabled);
}

bool usb_ep0_bootloader_mode()
{
    return soc::usb_device_driver().ep0_bootloader_mode();
}

std::int32_t usb_ep0_handle_setup(const setup_packet& setup)
{
    return soc::usb_device_driver().ep0_handle_setup(setup);
}

std::int32_t usb_ep0_send_data(const std::uint8_t* data, std::uint16_t len)
{
    return soc::usb_device_driver().ep0_send_data(data, len);
}

std::int32_t usb_ep0_send_zlp()
{
    return soc::usb_device_driver().ep0_send_zlp();
}

std::int32_t usb_ep0_poll_in_complete()
{
    return soc::usb_device_driver().ep0_poll_in_complete();
}

void usb_ep0_handle_in_interrupt()
{
    soc::usb_device_driver().ep0_handle_in_interrupt();
}

std::int32_t usb_ep0_handle_status_out()
{
    return soc::usb_device_driver().ep0_handle_status_out();
}

void usb_ep0_stall()
{
    soc::usb_device_driver().ep0_stall();
}

bool usb_ep0_is_stalled()
{
    return soc::usb_device_driver().ep0_is_stalled();
}

void usb_ep0_reset()
{
    soc::usb_device_driver().ep0_reset();
}

std::uint8_t usb_ep0_get_configuration()
{
    return soc::usb_device_driver().ep0_get_configuration();
}

std::uint8_t usb_ep0_get_deferred_address()
{
    return soc::usb_device_driver().ep0_get_deferred_address();
}

void usb_ep0_set_external_protocol(bool enabled)
{
    soc::usb_device_driver().ep0_set_external_protocol(enabled);
}

bool usb_ep0_external_protocol()
{
    return soc::usb_device_driver().ep0_external_protocol();
}

void usb_ep0_defer_address(std::uint8_t address)
{
    soc::usb_device_driver().ep0_defer_address(address);
}

std::int32_t usb_ep0_arm_status_out()
{
    return soc::usb_device_driver().ep0_arm_status_out();
}

std::int32_t usb_ep0_arm_out_data(std::uint8_t* buffer, std::uint16_t max_len)
{
    return soc::usb_device_driver().ep0_arm_out_data(buffer, max_len);
}

void usb_ep0_arm_for_setup()
{
    soc::usb_device_driver().ep0_arm_for_setup();
}

void usb_ep0_cancel_pending_transfers()
{
    soc::usb_device_driver().ep0_cancel_pending_transfers();
}

bool usb_ep0_take_xfer_completion(usb_ep0_xfer_completion* out)
{
    return soc::usb_device_driver().ep0_take_xfer_completion(out);
}

std::int32_t usb_ep0_push_out_data(const std::uint8_t* data, std::uint16_t len)
{
    return soc::usb_device_driver().ep0_push_out_data(data, len);
}

} // namespace hal
} // namespace hephaestus
