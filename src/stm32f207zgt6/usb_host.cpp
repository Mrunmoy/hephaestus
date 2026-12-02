// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_host.hpp"

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_host_init()
{
    return ::hephaestus::hal::error::k_no_sys;
}

void usb_host_stop() {}

std::int32_t usb_host_wait_device(std::uint32_t)
{
    return ::hephaestus::hal::error::k_no_sys;
}

bool usb_host_device_present()
{
    return false;
}

// ── enumerate ────────────────────────────────────────────────
std::int32_t usb_host_enumerate_msc(usb_host_msc_info*)
{
    return ::hephaestus::hal::error::k_no_sys;
}

// ── transfer ─────────────────────────────────────────────────
std::int32_t usb_host_control(const usb_setup_packet&, void*, std::uint16_t)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t usb_host_bulk_out(std::uint8_t, const void*, std::uint32_t)
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t usb_host_bulk_in(std::uint8_t, void*, std::uint32_t)
{
    return ::hephaestus::hal::error::k_no_sys;
}

// ── debug ────────────────────────────────────────────────────
std::uint32_t usb_host_debug_hprt()
{
    return 0;
}

std::uint32_t usb_host_debug_hcint(std::uint8_t)
{
    return 0;
}

std::uint32_t usb_host_debug_hfnum()
{
    return 0;
}
} // namespace hal
} // namespace hephaestus
