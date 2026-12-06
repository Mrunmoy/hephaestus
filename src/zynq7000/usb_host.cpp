// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB0 host SoC adapter delegating to drivers::chipidea_host.

#include "hephaestus/hal/usb_host.hpp"

#include "soc_env.hpp"

#include <cstdint>
#include <type_traits>

namespace
{

alignas(32) hephaestus::drivers::chipidea_ehci_qh s_host_qh{};
alignas(32) hephaestus::drivers::chipidea_ehci_qtd
    s_host_qtds[hephaestus::drivers::chipidea_host_arena::k_qtd_count]{};
alignas(32) std::uint8_t s_host_setup_buf[8]{};
alignas(32) std::uint8_t
    s_host_ctrl_buf[hephaestus::drivers::chipidea_host_arena::k_ctrl_buf_size]{};
alignas(32) std::uint8_t
    s_host_bulk_bounce[hephaestus::drivers::chipidea_host_arena::k_bulk_bounce_size]{};

hephaestus::drivers::chipidea_host s_usb_host{
    hephaestus::drivers::k_zynq7000_usb0_cfg,
    hephaestus::soc::env(),
    hephaestus::soc::usb_board_hooks(),
    hephaestus::drivers::chipidea_host_arena{
        .qh = &s_host_qh,
        .qtds = s_host_qtds,
        .setup_buf = s_host_setup_buf,
        .ctrl_buf = s_host_ctrl_buf,
        .bulk_bounce = s_host_bulk_bounce,
    },
};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::chipidea_host>);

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
