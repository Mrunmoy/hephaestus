// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 USB2 OTG_FS host SoC adapter delegating to drivers::dwc2_host.

#include "hephaestus/hal/usb_host.hpp"

#include "hephaestus/hal/rcc.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

class stm32h743_usb_host_hooks final : public hephaestus::drivers::dwc2_host_board_hooks
{
public:
    [[nodiscard]] std::int32_t
    enable_clocks_and_pins(hephaestus::core::mmio_bus& bus,
                           hephaestus::core::clock_gate* /*clocks*/) noexcept override
    {
        hephaestus::soc::prepare_usb2_fs_phy_and_pins(bus);
        return hephaestus::hal::error::k_ok;
    }

    void disable_clocks(hephaestus::core::clock_gate* /*clocks*/) noexcept override
    {
        hephaestus::hal::rcc_disable_usb_fs_clock();
    }
};

stm32h743_usb_host_hooks s_host_hooks{};
hephaestus::drivers::dwc2_host s_usb_host{hephaestus::drivers::k_stm32h743_usb2_fs_host_desc,
                                          hephaestus::soc::env(), s_host_hooks};

static_assert(std::is_trivially_destructible_v<stm32h743_usb_host_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::dwc2_host>);

} // namespace

namespace hephaestus
{
namespace hal
{

std::int32_t usb_host_init()
{
    return s_usb_host.init();
}

void usb_host_stop()
{
    s_usb_host.stop();
}

std::int32_t usb_host_wait_device(std::uint32_t timeout_ms)
{
    return s_usb_host.wait_device(timeout_ms);
}

bool usb_host_device_present()
{
    return s_usb_host.device_present();
}

std::int32_t usb_host_enumerate_msc(usb_host_msc_info* info)
{
    return s_usb_host.enumerate_msc(info);
}

std::int32_t usb_host_control(const usb_setup_packet& setup, void* data, std::uint16_t len)
{
    return s_usb_host.control(setup, data, len);
}

std::int32_t usb_host_bulk_out(std::uint8_t ep, const void* data, std::uint32_t len)
{
    return s_usb_host.bulk_out(ep, data, len);
}

std::int32_t usb_host_bulk_in(std::uint8_t ep, void* data, std::uint32_t len)
{
    return s_usb_host.bulk_in(ep, data, len);
}

std::uint32_t usb_host_debug_hprt()
{
    return s_usb_host.debug_hprt();
}

std::uint32_t usb_host_debug_hcint(std::uint8_t ch)
{
    return s_usb_host.debug_hcint(ch);
}

std::uint32_t usb_host_debug_hfnum()
{
    return s_usb_host.debug_hfnum();
}

} // namespace hal
} // namespace hephaestus
