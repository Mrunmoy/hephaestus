// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb.hpp"
#include "hephaestus/hal/usb_fifo_layout.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
std::int32_t usb_device_init(const usb_device_config& config)
{
    ::hephaestus::test::g_usb_init_calls.push_back({
        config.rx_fifo_words,
        config.ep0_tx_fifo_words,
        config.sof_interrupt,
        config.vbus_sensing,
    });

    std::uint32_t fifo_total = static_cast<std::uint32_t>(config.rx_fifo_words) +
                               static_cast<std::uint32_t>(config.ep0_tx_fifo_words) +
                               usb::k_bulk_tx_fifo_words;
    if (config.rx_fifo_words == 0 || config.ep0_tx_fifo_words == 0 ||
        fifo_total > usb::k_otg_fs_fifo_words)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::int32_t status = ::hephaestus::test::g_usb_init_status;
    if (status == ::hephaestus::hal::error::k_ok)
    {
        ::hephaestus::test::g_usb_initialized = true;
    }

    return status;
}

std::int32_t usb_device_start()
{
    if (!::hephaestus::test::g_usb_initialized)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ++::hephaestus::test::g_usb_start_count;
    std::int32_t status = ::hephaestus::test::g_usb_start_status;
    if (status == ::hephaestus::hal::error::k_ok)
    {
        ::hephaestus::test::g_usb_started = true;
    }
    return status;
}

void usb_device_stop()
{
    if (!::hephaestus::test::g_usb_initialized)
    {
        return;
    }

    ++::hephaestus::test::g_usb_stop_count;
    ::hephaestus::test::g_usb_started = false;
}

std::int32_t usb_device_process_rx_fifo()
{
    if (!::hephaestus::test::g_usb_initialized)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ++::hephaestus::test::g_usb_process_rx_fifo_count;
    return ::hephaestus::hal::error::k_no_data;
}

std::int32_t usb_device_poll_event(usb_device_event* out_event)
{
    if (out_event == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    *out_event = usb_device_event::none;

    if (!::hephaestus::test::g_usb_initialized || !::hephaestus::test::g_usb_started)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    if (::hephaestus::test::g_usb_event_read_pos >= ::hephaestus::test::g_usb_events.size())
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    usb_device_event event = static_cast<usb_device_event>(
        ::hephaestus::test::g_usb_events[::hephaestus::test::g_usb_event_read_pos++]);
    *out_event = event;

    if (event == usb_device_event::reset)
    {
        ::hephaestus::test::g_usb_enumerated = false;
    }
    else if (event == usb_device_event::enumerated)
    {
        ::hephaestus::test::g_usb_enumerated = true;
    }

    return ::hephaestus::hal::error::k_ok;
}

bool usb_device_enumerated()
{
    return ::hephaestus::test::g_usb_enumerated;
}

std::int32_t usb_device_bulk_receive(std::uint8_t* /* buf */, std::uint16_t /* max_len */)
{
    return ::hephaestus::hal::error::k_no_data;
}

std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len)
{
    if (buf == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return len;
}
} // namespace hal
} // namespace hephaestus
