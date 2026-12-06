// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 USB2 OTG_FS bulk endpoint adapter delegating to drivers::dwc2_device.

#include "hephaestus/hal/usb_bulk.hpp"

#include "soc_env.hpp"

namespace hephaestus
{
namespace hal
{

std::int32_t usb_bulk_init(std::uint8_t ep_num)
{
    return soc::usb_device_driver().bulk_init(ep_num);
}

std::int32_t usb_bulk_deinit(std::uint8_t ep_num)
{
    return soc::usb_device_driver().bulk_deinit(ep_num);
}

void usb_bulk_reset_fifo_map()
{
    soc::usb_device_driver().bulk_reset_fifo_map();
}

std::int32_t usb_bulk_send(std::uint8_t ep_num, const std::uint8_t* data, std::uint16_t len)
{
    return soc::usb_device_driver().bulk_send(ep_num, data, len);
}

std::int32_t usb_bulk_receive(std::uint8_t ep_num, std::uint8_t* buf, std::uint16_t max_len,
                              std::uint16_t* out_len)
{
    return soc::usb_device_driver().bulk_receive(ep_num, buf, max_len, out_len);
}

std::int32_t usb_bulk_queue_received_packet(std::uint8_t ep_num, const std::uint8_t* data,
                                            std::uint16_t len)
{
    return soc::usb_device_driver().bulk_queue_received_packet(ep_num, data, len);
}

std::int32_t usb_bulk_rearm_out(std::uint8_t ep_num)
{
    return soc::usb_device_driver().bulk_rearm_out(ep_num);
}

void usb_bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted)
{
    soc::usb_device_driver().bulk_set_halt(ep_num, in_endpoint, halted);
}

bool usb_bulk_is_halted(std::uint8_t ep_num, bool in_endpoint)
{
    return soc::usb_device_driver().bulk_is_halted(ep_num, in_endpoint);
}

std::int32_t usb_bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint)
{
    return soc::usb_device_driver().bulk_clear_halt(ep_num, in_endpoint);
}

bool usb_bulk_tx_ready(std::uint8_t ep_num)
{
    return soc::usb_device_driver().bulk_tx_ready(ep_num);
}

void usb_bulk_handle_in_interrupt()
{
    soc::usb_device_driver().bulk_handle_in_interrupt();
}

} // namespace hal
} // namespace hephaestus
