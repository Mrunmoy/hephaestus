// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB EP0 adapter delegating to drivers::chipidea_device.

#include "hephaestus/hal/usb_ep0.hpp"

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

} // namespace hal
} // namespace hephaestus
