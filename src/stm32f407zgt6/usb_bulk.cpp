// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_bulk.hpp"

#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_fifo_layout.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
namespace usb = ::hephaestus::hal::usb;

constexpr std::uint32_t k_otg_fs_base = 0x50000000;
constexpr std::uint32_t k_otg_fs_device_base = 0x50000800;

// FIFO configuration registers
constexpr std::uint32_t k_dieptxf1 = 0x104;
constexpr std::uint32_t k_grstctl = 0x010;
constexpr std::uint32_t k_grxfsiz = 0x024;
constexpr std::uint32_t k_dieptxf0 = 0x028;
constexpr std::uint32_t k_daintmsk = 0x01C;
constexpr std::uint32_t k_diepempmsk = 0x034;
constexpr std::uint32_t k_dctl = 0x004;
constexpr std::uint32_t k_dctl_cginak = 1U << 8;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5;
constexpr std::uint32_t k_grstctl_txfnum_shift = 6;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31;

// EP IN registers base (offset from device base per endpoint)
constexpr std::uint32_t k_diepctl_base = 0x100;
constexpr std::uint32_t k_dieptsiz_base = 0x110;
constexpr std::uint32_t k_dtxfsts_base = 0x118;
constexpr std::uint32_t k_ep_reg_spacing = 0x20;

// EP OUT registers base
constexpr std::uint32_t k_doepctl_base = 0x300;
constexpr std::uint32_t k_doeptsiz_base = 0x310;

// FIFO base per endpoint
constexpr std::uint32_t k_otg_fs_fifo_base = 0x50001000;
constexpr std::uint32_t k_fifo_spacing = 0x1000;

// Control bits
constexpr std::uint32_t k_ep_ena = 1U << 31;
constexpr std::uint32_t k_ep_dis = 1U << 30;
constexpr std::uint32_t k_cnak = 1U << 26;
constexpr std::uint32_t k_snak = 1U << 27;
constexpr std::uint32_t k_sd0_pid = 1U << 28;
constexpr std::uint32_t k_ep_stall = 1U << 21;
constexpr std::uint32_t k_usb_act_ep = 1U << 15;
constexpr std::uint32_t k_eptyp_bulk = 2U << 18;
constexpr std::uint32_t k_tx_fnum_shift = 22;

constexpr std::uint8_t k_max_bulk_ep = 1; // EP1 IN/OUT, matching the active descriptors
constexpr std::uint8_t k_rx_queue_depth = 4;

// Volatile: shared between main loop and interrupt/hardware contexts
volatile bool s_ep_initialized[k_max_bulk_ep] = {};
volatile bool s_ep_in_halted[k_max_bulk_ep] = {};
volatile bool s_ep_out_halted[k_max_bulk_ep] = {};

struct rx_packet
{
    std::uint8_t k_ep_num;
    std::uint16_t len;
    std::uint8_t data[usb::k_bulk_max_packet];
};

rx_packet s_rx_queue[k_rx_queue_depth] = {};
volatile std::uint8_t s_rx_head = 0;
volatile std::uint8_t s_rx_tail = 0;
volatile std::uint8_t s_rx_count = 0;

constexpr std::uint32_t k_diepint_base = 0x108;
constexpr std::uint32_t k_doepint_base = 0x308;
constexpr std::uint32_t k_diepint_xfrc = 1U << 0;
constexpr std::uint32_t k_diepint_epdisd = 1U << 1;
constexpr std::uint32_t k_diepint_ittxfe = 1U << 4;
constexpr std::uint32_t k_diepint_txfe = 1U << 7;
constexpr std::uint32_t k_ep_int_clear_mask = 0xFB7FU;
constexpr std::uint32_t k_ep_disable_timeout = 10000;

std::uint8_t s_tx_buffer[usb::k_bulk_max_packet] = {};
std::uint16_t s_tx_length = 0;
std::uint16_t s_tx_offset = 0;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void disable_endpoint(std::uint32_t ctl_addr)
{
    std::uint32_t int_addr = ctl_addr + 8U;
    if ((reg(ctl_addr) & k_ep_ena) == 0)
    {
        reg(ctl_addr) |= k_snak;
        return;
    }

    // EPENA is set-only; writing 0 does not stop an in-progress transfer.
    // A leftover EPENA with DIEPTSIZ=0 answers the next IN with a ZLP.
    // Wait for EPDISD like EP0 abort; polling EPENA alone can time out
    // before the core drops the bit.
    reg(int_addr) = k_diepint_epdisd;
    reg(ctl_addr) |= (k_snak | k_ep_dis);
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(int_addr) & k_diepint_epdisd) != 0)
        {
            break;
        }
    }
    reg(int_addr) = k_diepint_epdisd | k_diepint_xfrc | k_diepint_ittxfe;
}

void flush_ep_tx_fifo(std::uint8_t k_ep_num)
{
    std::uint32_t grstctl_addr = k_otg_fs_base + k_grstctl;
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(grstctl_addr) & k_grstctl_ahbidl) != 0)
        {
            break;
        }
    }

    reg(grstctl_addr) =
        (static_cast<std::uint32_t>(k_ep_num) << k_grstctl_txfnum_shift) | k_grstctl_txfflsh;
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(grstctl_addr) & k_grstctl_txfflsh) == 0)
        {
            break;
        }
    }
}

void fill_bulk_tx_fifo(std::uint8_t k_ep_num)
{
    if (s_tx_offset >= s_tx_length)
    {
        reg(k_otg_fs_device_base + k_diepempmsk) &= ~(1U << k_ep_num);
        return;
    }

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    const std::uint32_t remaining =
        static_cast<std::uint32_t>(s_tx_length) - static_cast<std::uint32_t>(s_tx_offset);
    const std::uint32_t needed_words = (remaining + 3U) / 4U;
    if ((reg(k_otg_fs_device_base + k_dtxfsts_base + ep_offset) & 0xFFFFU) < needed_words)
    {
        return;
    }

    std::uint32_t fifo_addr =
        k_otg_fs_fifo_base + static_cast<std::uint32_t>(k_ep_num) * k_fifo_spacing;
    for (std::uint32_t i = 0; i < needed_words; ++i)
    {
        std::uint32_t word = 0;
        std::uint32_t bytes_left = remaining - (i * 4U);
        std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(&word, s_tx_buffer + s_tx_offset + (i * 4U), to_copy);
        reg(fifo_addr) = word;
        __asm volatile("dsb" ::: "memory");
    }
    s_tx_offset = s_tx_length;
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~(1U << k_ep_num);
}

struct irq_guard
{
    irq_guard()
    {
        __asm volatile("mrs %0, primask" : "=r"(m_primask));
        __asm volatile("cpsid i" ::: "memory");
    }

    ~irq_guard()
    {
        __asm volatile("msr primask, %0" ::"r"(m_primask) : "memory");
    }

    irq_guard(const irq_guard&) = delete;
    irq_guard& operator=(const irq_guard&) = delete;

    std::uint32_t m_primask = 0;
};

void configure_fifos()
{
    // Re-initialize DIEPTXF registers after core reset. The start offset
    // follows the configured RX FIFO and EP0 TX FIFO instead of assuming
    // the default usb_device_config layout.
    std::uint32_t rx_words = reg(k_otg_fs_base + k_grxfsiz) & 0xFFFFU;
    std::uint32_t ep0_tx = reg(k_otg_fs_base + k_dieptxf0);
    std::uint32_t ep0_start = ep0_tx & 0xFFFFU;
    std::uint32_t ep0_words = (ep0_tx >> 16) & 0xFFFFU;
    std::uint32_t ep1_start = ep0_start + ep0_words;
    if (ep1_start < rx_words)
    {
        ep1_start = rx_words;
    }
    reg(k_otg_fs_base + k_dieptxf1) = (usb::k_bulk_ep1_tx_fifo_words << 16) | ep1_start;
}

void reset_queue_for_endpoint(std::uint8_t k_ep_num)
{
    irq_guard guard;
    rx_packet kept[k_rx_queue_depth] = {};
    std::uint8_t kept_count = 0;

    for (std::uint8_t i = 0; i < s_rx_count; ++i)
    {
        const rx_packet& pkt = s_rx_queue[(s_rx_head + i) % k_rx_queue_depth];
        if (pkt.k_ep_num != k_ep_num)
        {
            kept[kept_count++] = pkt;
        }
    }

    for (std::uint8_t i = 0; i < kept_count; ++i)
    {
        s_rx_queue[i] = kept[i];
    }
    s_rx_head = 0;
    s_rx_tail = kept_count % k_rx_queue_depth;
    s_rx_count = kept_count;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_bulk_init(std::uint8_t k_ep_num)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    irq_guard guard;

    configure_fifos();

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    disable_endpoint(k_otg_fs_device_base + k_diepctl_base + ep_offset);
    disable_endpoint(k_otg_fs_device_base + k_doepctl_base + ep_offset);
    flush_ep_tx_fifo(k_ep_num);
    reg(k_otg_fs_device_base + k_dieptsiz_base + ep_offset) = 0;
    s_tx_length = 0;
    s_tx_offset = 0;
    reg(k_otg_fs_device_base + k_diepint_base + ep_offset) = k_ep_int_clear_mask;
    reg(k_otg_fs_device_base + k_doepint_base + ep_offset) = k_ep_int_clear_mask;

    // Configure EP IN (device-to-host). Leave EPENA clear and NAK set so a
    // host IN before the first usb_bulk_send is NAK'd, not completed as a ZLP.
    std::uint32_t diepctl = k_usb_act_ep | k_eptyp_bulk | k_sd0_pid | usb::k_bulk_max_packet;
    diepctl |= (static_cast<std::uint32_t>(k_ep_num) << k_tx_fnum_shift);
    diepctl |= k_snak;
    reg(k_otg_fs_device_base + k_diepctl_base + ep_offset) = diepctl;

    // Configure EP OUT (host-to-device)
    std::uint32_t doepctl = k_usb_act_ep | k_eptyp_bulk | k_sd0_pid | usb::k_bulk_max_packet;
    reg(k_otg_fs_device_base + k_doepctl_base + ep_offset) = doepctl;

    // Prepare OUT endpoint for reception: 1 packet, 64 bytes
    reg(k_otg_fs_device_base + k_doeptsiz_base + ep_offset) = (1U << 19) | usb::k_bulk_max_packet;

    // Enable EP OUT and clear NAK so the endpoint can receive packets.
    // This must come after DOEPTSIZ is programmed.
    reg(k_otg_fs_device_base + k_doepctl_base + ep_offset) |= (k_ep_ena | k_cnak);

    // Unmask EP1 IN only. DIEPMSK already has XFRC; usb_bulk_handle_in_interrupt
    // must W1C DIEPINT1 or GINTSTS.IEPINT stays set and the USB ISR spins.
    // Leave EP1 OUT masked: bulk RX is RXFLVL-driven.
    reg(k_otg_fs_device_base + k_daintmsk) |= (1U << k_ep_num);

    s_ep_initialized[k_ep_num - 1] = true;
    s_ep_in_halted[k_ep_num - 1] = false;
    s_ep_out_halted[k_ep_num - 1] = false;
    reset_queue_for_endpoint(k_ep_num);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_deinit(std::uint8_t k_ep_num)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    irq_guard guard;

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    disable_endpoint(k_otg_fs_device_base + k_diepctl_base + ep_offset);
    disable_endpoint(k_otg_fs_device_base + k_doepctl_base + ep_offset);
    flush_ep_tx_fifo(k_ep_num);
    s_tx_length = 0;
    s_tx_offset = 0;
    reg(k_otg_fs_device_base + k_diepint_base + ep_offset) = k_ep_int_clear_mask;
    reg(k_otg_fs_device_base + k_doepint_base + ep_offset) = k_ep_int_clear_mask;
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~(1U << k_ep_num);
    reg(k_otg_fs_device_base + k_daintmsk) &= ~(1U << k_ep_num);

    s_ep_initialized[k_ep_num - 1] = false;
    s_ep_in_halted[k_ep_num - 1] = false;
    s_ep_out_halted[k_ep_num - 1] = false;
    reset_queue_for_endpoint(k_ep_num);
    return ::hephaestus::hal::error::k_ok;
}

void usb_bulk_reset_fifo_map()
{
    configure_fifos();
}

// ── transfer ─────────────────────────────────────────────────
std::int32_t usb_bulk_send(std::uint8_t k_ep_num, const std::uint8_t* data, std::uint16_t len)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (data == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len > usb::k_bulk_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    irq_guard guard;

    if (!s_ep_initialized[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (s_ep_in_halted[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    if ((reg(k_otg_fs_device_base + k_diepctl_base + ep_offset) & k_ep_ena) != 0)
    {
        // EPENA means a transfer is still armed. Do not EPDIS/flush it:
        // that drops a packet the host has not IN'd yet. Init already
        // recovered leftover empty EPENA. Callers must retry on k_busy.
        return ::hephaestus::hal::error::k_busy;
    }

    std::memcpy(s_tx_buffer, data, len);
    s_tx_length = len;
    s_tx_offset = 0;

    // Match ST USB_EPStartXfer + EP0: DIEPTSIZ, unmask TXFE, EPENA|CNAK
    // in one write, then load the FIFO while DTXFSTS has room. SNAK then
    // EPENA without CNAK does not latch enable on this core, so FIFO
    // writes are dropped and CNAK completes the host IN as a ZLP.
    reg(k_otg_fs_device_base + k_diepint_base + ep_offset) = k_ep_int_clear_mask;
    reg(k_otg_fs_device_base + k_dieptsiz_base + ep_offset) = (1U << 19) | len;
    __asm volatile("dsb" ::: "memory");
    reg(k_otg_fs_device_base + k_dctl) |= k_dctl_cginak;
    reg(k_otg_fs_device_base + k_diepempmsk) |= (1U << k_ep_num);
    __asm volatile("dsb" ::: "memory");
    reg(k_otg_fs_device_base + k_diepctl_base + ep_offset) |= (k_ep_ena | k_cnak);
    __asm volatile("dsb" ::: "memory");

    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        std::uint32_t needed_words = (static_cast<std::uint32_t>(len) + 3U) / 4U;
        std::uint32_t diepint = reg(k_otg_fs_device_base + k_diepint_base + ep_offset);
        std::uint32_t free_words = reg(k_otg_fs_device_base + k_dtxfsts_base + ep_offset) & 0xFFFFU;
        if (((diepint & k_diepint_txfe) != 0) || (free_words >= needed_words))
        {
            break;
        }
    }
    fill_bulk_tx_fifo(k_ep_num);

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_receive(std::uint8_t k_ep_num, std::uint8_t* buf, std::uint16_t max_len,
                              std::uint16_t* out_len)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (buf == nullptr || out_len == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    rx_packet pkt{};
    {
        irq_guard guard;

        if (s_rx_count == 0)
        {
            *out_len = 0;
            return ::hephaestus::hal::error::k_no_data;
        }

        std::uint8_t found = k_rx_queue_depth;
        for (std::uint8_t i = 0; i < s_rx_count; ++i)
        {
            std::uint8_t idx = (s_rx_head + i) % k_rx_queue_depth;
            if (s_rx_queue[idx].k_ep_num == k_ep_num)
            {
                found = idx;
                break;
            }
        }

        if (found == k_rx_queue_depth)
        {
            *out_len = 0;
            return ::hephaestus::hal::error::k_no_data;
        }

        pkt = s_rx_queue[found];

        rx_packet kept[k_rx_queue_depth] = {};
        std::uint8_t kept_count = 0;
        for (std::uint8_t i = 0; i < s_rx_count; ++i)
        {
            std::uint8_t idx = (s_rx_head + i) % k_rx_queue_depth;
            if (idx != found)
            {
                kept[kept_count++] = s_rx_queue[idx];
            }
        }
        for (std::uint8_t i = 0; i < kept_count; ++i)
        {
            s_rx_queue[i] = kept[i];
        }
        s_rx_head = 0;
        s_rx_tail = kept_count % k_rx_queue_depth;
        s_rx_count = kept_count;
    }

    if (max_len < pkt.len)
    {
        *out_len = 0;
        return ::hephaestus::hal::error::k_no_mem;
    }

    std::memcpy(buf, pkt.data, pkt.len);
    *out_len = pkt.len;

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_queue_received_packet(std::uint8_t k_ep_num, const std::uint8_t* data,
                                            std::uint16_t len)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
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

    irq_guard guard;
    if (!s_ep_initialized[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (s_rx_count == k_rx_queue_depth)
    {
        return ::hephaestus::hal::error::k_no_mem;
    }

    rx_packet& pkt = s_rx_queue[s_rx_tail];
    pkt.k_ep_num = k_ep_num;
    pkt.len = len;
    if (len > 0)
    {
        std::memcpy(pkt.data, data, len);
    }
    s_rx_tail = static_cast<std::uint8_t>((s_rx_tail + 1u) % k_rx_queue_depth);
    s_rx_count = static_cast<std::uint8_t>(s_rx_count + 1u);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_bulk_rearm_out(std::uint8_t k_ep_num)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    irq_guard guard;

    if (!s_ep_initialized[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    reg(k_otg_fs_device_base + k_doeptsiz_base + ep_offset) = (1U << 19) | usb::k_bulk_max_packet;
    reg(k_otg_fs_device_base + k_doepctl_base + ep_offset) |= (k_ep_ena | k_cnak);
    return ::hephaestus::hal::error::k_ok;
}

// ── halt ─────────────────────────────────────────────────────
void usb_bulk_set_halt(std::uint8_t k_ep_num, bool in_endpoint, bool halted)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return;
    }

    irq_guard guard;

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    volatile bool& halt_flag =
        in_endpoint ? s_ep_in_halted[k_ep_num - 1] : s_ep_out_halted[k_ep_num - 1];
    std::uint32_t ctl_addr =
        k_otg_fs_device_base + (in_endpoint ? k_diepctl_base : k_doepctl_base) + ep_offset;

    halt_flag = halted;
    if (halted)
    {
        reg(ctl_addr) |= k_ep_stall;
    }
    else
    {
        reg(ctl_addr) = (reg(ctl_addr) & ~k_ep_stall) | k_sd0_pid;
    }
}

bool usb_bulk_is_halted(std::uint8_t k_ep_num, bool in_endpoint)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return false;
    }
    return in_endpoint ? s_ep_in_halted[k_ep_num - 1] : s_ep_out_halted[k_ep_num - 1];
}

std::int32_t usb_bulk_clear_halt(std::uint8_t k_ep_num, bool in_endpoint)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!s_ep_initialized[k_ep_num - 1])
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    usb_bulk_set_halt(k_ep_num, in_endpoint, false);
    return usb_bulk_init(k_ep_num);
}

bool usb_bulk_tx_ready(std::uint8_t k_ep_num)
{
    if (k_ep_num == 0 || k_ep_num > k_max_bulk_ep)
    {
        return false;
    }
    if (!s_ep_initialized[k_ep_num - 1])
    {
        return false;
    }
    if (s_ep_in_halted[k_ep_num - 1])
    {
        return false;
    }

    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    std::uint32_t free_words = reg(k_otg_fs_device_base + k_dtxfsts_base + ep_offset) & 0xFFFF;

    // Ready if at least 64 bytes (16 words) available
    return free_words >= 16;
}

// ── interrupt ────────────────────────────────────────────────
void usb_bulk_handle_in_interrupt()
{
    if (!s_ep_initialized[0])
    {
        return;
    }

    constexpr std::uint8_t k_ep_num = 1;
    std::uint32_t ep_offset = static_cast<std::uint32_t>(k_ep_num) * k_ep_reg_spacing;
    std::uint32_t diepint = reg(k_otg_fs_device_base + k_diepint_base + ep_offset);
    std::uint32_t emp_msk = reg(k_otg_fs_device_base + k_diepempmsk) & (1U << k_ep_num);

    if ((emp_msk != 0) && ((diepint & k_diepint_txfe) != 0))
    {
        fill_bulk_tx_fifo(k_ep_num);
    }

    if ((diepint & k_diepint_ittxfe) != 0)
    {
        fill_bulk_tx_fifo(k_ep_num);
    }

    // W1C so GINTSTS.IEPINT can drop. Leaving XFRC sticky spins the USB ISR.
    reg(k_otg_fs_device_base + k_diepint_base + ep_offset) =
        diepint & (k_diepint_xfrc | k_diepint_epdisd | k_diepint_ittxfe);
}
} // namespace hal
} // namespace hephaestus
