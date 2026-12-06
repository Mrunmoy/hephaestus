// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "mock_registers.hpp"

#include <vector>

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint8_t k_max_bulk_ep = 1;
}

std::int32_t usb_bulk_init(std::uint8_t ep_num)
{
    ::hephaestus::test::g_usb_bulk_init_calls.push_back({ep_num});

    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1] = true;
    ::hephaestus::test::g_usb_bulk_ep_in_halted[ep_num - 1] = false;
    ::hephaestus::test::g_usb_bulk_ep_out_halted[ep_num - 1] = false;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_deinit(std::uint8_t ep_num)
{
    ::hephaestus::test::g_usb_bulk_deinit_calls.push_back({ep_num});

    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1] = false;
    ::hephaestus::test::g_usb_bulk_ep_in_halted[ep_num - 1] = false;
    ::hephaestus::test::g_usb_bulk_ep_out_halted[ep_num - 1] = false;
    return ::hephaestus::hal::error::k_ok;
}

void usb_bulk_reset_fifo_map()
{
    ++::hephaestus::test::g_usb_bulk_reset_fifo_map_count;
}

std::int32_t usb_bulk_send(std::uint8_t ep_num, const std::uint8_t* data, std::uint16_t len)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (::hephaestus::test::g_usb_bulk_ep_in_halted[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (data == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len > usb::k_bulk_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::bulk_send_call call;
    call.ep_num = ep_num;
    call.length = len;
    if (data != nullptr && len > 0)
    {
        call.data.assign(data, data + len);
    }
    ::hephaestus::test::g_usb_bulk_send_calls.push_back(call);

    return ::hephaestus::test::g_usb_bulk_send_status;
}

std::int32_t usb_bulk_receive(std::uint8_t ep_num, std::uint8_t* buf, std::uint16_t max_len,
                              std::uint16_t* out_len)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (buf == nullptr || out_len == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    if (::hephaestus::test::g_usb_bulk_rx_read_pos >=
        ::hephaestus::test::g_usb_bulk_rx_packets.size())
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_data;
    }

    const std::vector<std::uint8_t>& pkt =
        ::hephaestus::test::g_usb_bulk_rx_packets[::hephaestus::test::g_usb_bulk_rx_read_pos++];
    if (pkt.size() > usb::k_bulk_max_packet)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_invalid;
    }
    if (pkt.size() > max_len)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_mem;
    }

    std::uint16_t to_copy = static_cast<std::uint16_t>(pkt.size());

    for (std::uint16_t i = 0; i < to_copy; ++i)
    {
        buf[i] = pkt[i];
    }
    *out_len = to_copy;

    return ::hephaestus::hal::error::k_ok;
}

void usb_bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return;
    }

    if (in_endpoint)
    {
        ::hephaestus::test::g_usb_bulk_ep_in_halted[ep_num - 1] = halted;
    }
    else
    {
        ::hephaestus::test::g_usb_bulk_ep_out_halted[ep_num - 1] = halted;
    }
}

bool usb_bulk_is_halted(std::uint8_t ep_num, bool in_endpoint)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return false;
    }
    return in_endpoint ? ::hephaestus::test::g_usb_bulk_ep_in_halted[ep_num - 1]
                       : ::hephaestus::test::g_usb_bulk_ep_out_halted[ep_num - 1];
}

std::int32_t usb_bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint)
{
    ::hephaestus::test::g_usb_bulk_clear_halt_calls.push_back({ep_num});
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    usb_bulk_set_halt(ep_num, in_endpoint, false);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_queue_received_packet(std::uint8_t ep_num, const std::uint8_t* data,
                                            std::uint16_t len)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (data == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len > usb::k_bulk_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::vector<std::uint8_t> packet;
    if (len > 0)
    {
        packet.assign(data, data + len);
    }
    ::hephaestus::test::g_usb_bulk_rx_packets.push_back(packet);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_rearm_out(std::uint8_t ep_num)
{
    ::hephaestus::test::g_usb_bulk_rearm_out_calls.push_back({ep_num});

    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return ::hephaestus::hal::error::k_ok;
}

bool usb_bulk_tx_ready(std::uint8_t ep_num)
{
    if (ep_num == 0 || ep_num > k_max_bulk_ep)
    {
        return false;
    }
    if (!::hephaestus::test::g_usb_bulk_ep_initialized[ep_num - 1])
    {
        return false;
    }
    return ::hephaestus::test::g_usb_bulk_tx_ready;
}

void usb_bulk_handle_in_interrupt() {}
} // namespace hal
} // namespace hephaestus
