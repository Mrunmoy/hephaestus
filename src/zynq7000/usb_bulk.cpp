// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB1 bulk endpoint pair (EP1 IN/OUT) on the ChipIdea device controller.
// Phase 45. Polling-only: completions are reaped from usb_bulk_receive(), usb_bulk_send(),
// usb_bulk_tx_ready() and usb_bulk_handle_in_interrupt() (called by usb_device_process_rx_fifo()).
//
// OUT model: one 64-byte dTD is kept primed. When the host completes it, the packet is
// copied into a small software queue and the dTD is re-primed. If the queue is full the
// re-prime is deferred (the controller NAKs the host) until usb_bulk_receive() drains a slot.

#include "hephaestus/hal/usb_bulk.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "usb_device_internal.hpp"

#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
using namespace hephaestus::hal::zynqusb;

constexpr std::uint8_t k_max_bulk_ep = 1; // EP1 IN/OUT, matching the active descriptors
constexpr std::uint8_t k_rx_queue_depth = 4;

struct rx_packet
{
    std::uint8_t ep_num;
    std::uint16_t len;
    std::uint8_t data[::hephaestus::hal::usb::k_bulk_max_packet];
};

bool s_ep_initialized[k_max_bulk_ep] = {};
bool s_ep_in_halted[k_max_bulk_ep] = {};
bool s_ep_out_halted[k_max_bulk_ep] = {};

rx_packet s_rx_queue[k_rx_queue_depth] = {};
std::uint8_t s_rx_head = 0;
std::uint8_t s_rx_tail = 0;
std::uint8_t s_rx_count = 0;

bool valid_ep(std::uint8_t ep_num)
{
    return ep_num != 0 && ep_num <= k_max_bulk_ep;
}

void reset_queue()
{
    s_rx_head = 0;
    s_rx_tail = 0;
    s_rx_count = 0;
}

volatile std::uint32_t& ep_ctrl(std::uint8_t ep_num)
{
    return reg(k_endpt_ctrl0 + 4u * ep_num);
}

// Reap a completed OUT dTD into the queue and re-prime if there is room.
void service_out(std::uint8_t ep_num)
{
    if (!s_ep_initialized[ep_num - 1] || s_ep_out_halted[ep_num - 1])
    {
        return;
    }

    std::uint16_t got = 0;
    const xfer_state st = xfer_poll(ep_num, false, &got);
    if (st == xfer_state::done && got > 0u)
    {
        if (::hephaestus::hal::usb_bulk_queue_received_packet(ep_num, rx_buffer(ep_num), got) !=
            ::hephaestus::hal::error::k_ok)
        {
            // The queue is full. The endpoint is still re-armed below.
        }
    }
    if (st == xfer_state::done || st == xfer_state::error)
    {
        if (::hephaestus::hal::usb_bulk_rearm_out(ep_num) != ::hephaestus::hal::error::k_ok)
        {
            // OUT stays idle until a later rearm.
        }
        return;
    }
    if (st == xfer_state::idle)
    {
        // Earlier re-prime was deferred (queue full) or never done: retry now.
        if (::hephaestus::hal::usb_bulk_rearm_out(ep_num) != ::hephaestus::hal::error::k_ok)
        {
            // OUT stays idle until a later rearm.
        }
    }
}

// Reap a completed IN dTD (frees the slot for the next usb_bulk_send).
void service_in(std::uint8_t ep_num)
{
    if (!s_ep_initialized[ep_num - 1])
    {
        return;
    }
    if (xfer_poll(ep_num, true, nullptr) == xfer_state::error)
    {
        // The poll cancelled the dTD. The IN slot is free for the next send.
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_bulk_init(std::uint8_t ep_num)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    xfer_cancel(ep_num, true);
    xfer_cancel(ep_num, false);

    // Bulk type both directions, data toggle reset to DATA0, both enabled, no stall.
    ep_ctrl(ep_num) = (k_ep_type_bulk << k_ctrl_rx_type_shift) | k_ctrl_rx_toggle_reset |
                      k_ctrl_rx_enable | (k_ep_type_bulk << k_ctrl_tx_type_shift) |
                      k_ctrl_tx_toggle_reset | k_ctrl_tx_enable;

    s_ep_initialized[ep_num - 1] = true;
    s_ep_in_halted[ep_num - 1] = false;
    s_ep_out_halted[ep_num - 1] = false;
    reset_queue();
    return usb_bulk_rearm_out(ep_num);
}

std::int32_t usb_bulk_deinit(std::uint8_t ep_num)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    xfer_cancel(ep_num, true);
    xfer_cancel(ep_num, false);
    ep_ctrl(ep_num) = 0;

    s_ep_initialized[ep_num - 1] = false;
    s_ep_in_halted[ep_num - 1] = false;
    s_ep_out_halted[ep_num - 1] = false;
    reset_queue();
    return ::hephaestus::hal::error::k_ok;
}

void usb_bulk_reset_fifo_map()
{
    // ChipIdea endpoints use fixed internal FIFOs; there is no TX FIFO map to restore.
}

// ── transfer ─────────────────────────────────────────────────
std::int32_t usb_bulk_send(std::uint8_t ep_num, const std::uint8_t* data, std::uint16_t len)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (data == nullptr || len == 0u || len > usb::k_bulk_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[ep_num - 1] || s_ep_in_halted[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    service_in(ep_num);
    if (xfer_pending(ep_num, true))
    {
        return ::hephaestus::hal::error::k_busy;
    }
    return xfer_start(ep_num, true, data, len);
}

std::int32_t usb_bulk_receive(std::uint8_t ep_num, std::uint8_t* buf, std::uint16_t max_len,
                              std::uint16_t* out_len)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (buf == nullptr || out_len == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    service_out(ep_num);

    if (s_rx_count == 0u)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_data;
    }

    // Single endpoint: the queue head is always for ep_num.
    const rx_packet& pkt = s_rx_queue[s_rx_head];
    if (pkt.ep_num != ep_num)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_data;
    }
    if (max_len < pkt.len)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_mem;
    }

    std::memcpy(buf, pkt.data, pkt.len);
    *out_len = pkt.len;
    s_rx_head = static_cast<std::uint8_t>((s_rx_head + 1u) % k_rx_queue_depth);
    --s_rx_count;

    // A slot was freed: resume OUT reception if it had been deferred.
    if (usb_bulk_rearm_out(ep_num) != ::hephaestus::hal::error::k_ok)
    {
        // The packet is already copied out. OUT stays idle until a later rearm.
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_queue_received_packet(std::uint8_t ep_num, const std::uint8_t* data,
                                            std::uint16_t len)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if ((data == nullptr && len > 0u) || len > usb::k_bulk_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (s_rx_count == k_rx_queue_depth)
    {
        return ::hephaestus::hal::error::k_no_mem;
    }

    rx_packet& pkt = s_rx_queue[s_rx_tail];
    pkt.ep_num = ep_num;
    pkt.len = len;
    if (len > 0u)
    {
        std::memcpy(pkt.data, data, len);
    }
    s_rx_tail = static_cast<std::uint8_t>((s_rx_tail + 1u) % k_rx_queue_depth);
    ++s_rx_count;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_rearm_out(std::uint8_t ep_num)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (s_ep_out_halted[ep_num - 1] || xfer_pending(ep_num, false))
    {
        return ::hephaestus::hal::error::k_ok;
    }
    // Leave the endpoint NAKing while the software queue cannot take another packet.
    if (s_rx_count == k_rx_queue_depth)
    {
        return ::hephaestus::hal::error::k_ok;
    }
    return xfer_start(ep_num, false, nullptr, usb::k_bulk_max_packet);
}

// ── halt ─────────────────────────────────────────────────────
void usb_bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted)
{
    if (!valid_ep(ep_num))
    {
        return;
    }

    bool& flag = in_endpoint ? s_ep_in_halted[ep_num - 1] : s_ep_out_halted[ep_num - 1];
    const std::uint32_t stall_bit = in_endpoint ? k_ctrl_tx_stall : k_ctrl_rx_stall;
    const std::uint32_t toggle_reset =
        in_endpoint ? k_ctrl_tx_toggle_reset : k_ctrl_rx_toggle_reset;

    flag = halted;
    if (halted)
    {
        ep_ctrl(ep_num) |= stall_bit;
        return;
    }
    // Clearing a halt resets the data toggle to DATA0 (USB 2.0 9.4.5).
    ep_ctrl(ep_num) = (ep_ctrl(ep_num) & ~stall_bit) | toggle_reset;
}

bool usb_bulk_is_halted(std::uint8_t ep_num, bool in_endpoint)
{
    if (!valid_ep(ep_num))
    {
        return false;
    }
    return in_endpoint ? s_ep_in_halted[ep_num - 1] : s_ep_out_halted[ep_num - 1];
}

std::int32_t usb_bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint)
{
    if (!valid_ep(ep_num))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    usb_bulk_set_halt(ep_num, in_endpoint, false);
    if (!in_endpoint)
    {
        return usb_bulk_rearm_out(ep_num);
    }
    return ::hephaestus::hal::error::k_ok;
}

bool usb_bulk_tx_ready(std::uint8_t ep_num)
{
    if (!valid_ep(ep_num))
    {
        return false;
    }
    if (!s_ep_initialized[ep_num - 1] || s_ep_in_halted[ep_num - 1])
    {
        return false;
    }
    service_in(ep_num);
    return !xfer_pending(ep_num, true);
}

// ── interrupt ────────────────────────────────────────────────
void usb_bulk_handle_in_interrupt()
{
    if (!s_ep_initialized[0])
    {
        return;
    }
    service_in(1);
    service_out(1);
}
} // namespace hal
} // namespace hephaestus
