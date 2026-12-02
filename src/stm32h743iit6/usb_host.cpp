// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 USB2 OTG FS host (DWC2). Register-level; no ST HAL.
// FK743M2-IIT6: PA11/PA12, VBUS tied to header 5 V, no VBUS sense pin.

#include "hephaestus/hal/usb_host.hpp"

#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_otg = 0x40080000;
constexpr std::uint32_t k_host = 0x40080400;
constexpr std::uint32_t k_pwr = 0x58024800;

constexpr std::uint32_t k_gahbcfg = 0x008;
constexpr std::uint32_t k_gusbcfg = 0x00C;
constexpr std::uint32_t k_grstctl = 0x010;
constexpr std::uint32_t k_gintsts = 0x014;
constexpr std::uint32_t k_gintmsk = 0x018;
constexpr std::uint32_t k_grxstsp = 0x020;
constexpr std::uint32_t k_grxfsiz = 0x024;
constexpr std::uint32_t k_hnptxfsiz = 0x028;
constexpr std::uint32_t k_gotgctl = 0x000;
constexpr std::uint32_t k_gccfg = 0x038;
constexpr std::uint32_t k_hptxfsiz = 0x100;
constexpr std::uint32_t k_hcfg = 0x000;
constexpr std::uint32_t k_hfir = 0x004;
constexpr std::uint32_t k_hprt = 0x040;

constexpr std::uint32_t k_grstctl_csrst = 1U << 0;
constexpr std::uint32_t k_grstctl_rxfflsh = 1U << 4;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31;
constexpr std::uint32_t k_gusbcfg_physel = 1U << 6;
constexpr std::uint32_t k_gusbcfg_fhmod = 1U << 29;
constexpr std::uint32_t k_gusbcfg_fdmod = 1U << 30;
constexpr std::uint32_t k_gccfg_pwrdwn = 1U << 16;
constexpr std::uint32_t k_gccfg_vbden = 1U << 21;
// No OTG_FS_VBUS pin on FK743: override VBUS/session-valid so host mode
// still arms the port when VBUS is hard-tied to the 5 V rail.
constexpr std::uint32_t k_gotgctl_vbvaloen = 1U << 2;
constexpr std::uint32_t k_gotgctl_vbvaloval = 1U << 3;
constexpr std::uint32_t k_gotgctl_avaloen = 1U << 4;
constexpr std::uint32_t k_gotgctl_avaloval = 1U << 5;
constexpr std::uint32_t k_gintsts_cmod_host = 1U << 0;
constexpr std::uint32_t k_gint_rxflvl = 1U << 4;

constexpr std::uint32_t k_hprt_pena = 1U << 2;
constexpr std::uint32_t k_hprt_pcenchng = 1U << 3;
constexpr std::uint32_t k_hprt_pocchng = 1U << 5;
constexpr std::uint32_t k_hprt_prst = 1U << 8;
constexpr std::uint32_t k_hprt_pppwr = 1U << 12;
constexpr std::uint32_t k_hprt_pcsts = 1U << 0;
constexpr std::uint32_t k_hprt_pcdet = 1U << 1;
constexpr std::uint32_t k_hprt_pen = 1U << 2;
constexpr std::uint32_t k_hprt_w1c = k_hprt_pcenchng | k_hprt_pocchng | k_hprt_pcdet | (1U << 5);

constexpr std::uint32_t k_hcint_xfrc = 1U << 0;
constexpr std::uint32_t k_hcint_chh = 1U << 1;
constexpr std::uint32_t k_hcint_stall = 1U << 3;
constexpr std::uint32_t k_hcint_nak = 1U << 4;
constexpr std::uint32_t k_hcint_ack = 1U << 5;
constexpr std::uint32_t k_hcint_txerr = 1U << 7;
constexpr std::uint32_t k_hcint_bberr = 1U << 8;
constexpr std::uint32_t k_hcint_frmor = 1U << 9;
constexpr std::uint32_t k_hcint_dterr = 1U << 10;

constexpr std::uint32_t k_pid_data0 = 0;
constexpr std::uint32_t k_pid_data1 = 2;
constexpr std::uint32_t k_pid_setup = 3;

constexpr std::uint8_t k_ch_ctrl_out = 0;
constexpr std::uint8_t k_ch_ctrl_in = 1;
constexpr std::uint8_t k_ch_bulk_out = 2;
constexpr std::uint8_t k_ch_bulk_in = 3;

constexpr std::uint8_t k_req_get_descriptor = 6;
constexpr std::uint8_t k_req_set_address = 5;
constexpr std::uint8_t k_req_set_configuration = 9;
constexpr std::uint8_t k_desc_device = 1;
constexpr std::uint8_t k_desc_config = 2;
constexpr std::uint8_t k_msc_class = 8;
constexpr std::uint8_t k_msc_scsi = 6;
constexpr std::uint8_t k_msc_bot = 0x50;

bool g_ready = false;
bool g_present = false;
std::uint8_t g_addr = 0;
std::uint16_t g_ep0_mps = 64;
std::uint8_t g_bulk_out_toggle = 0;
std::uint8_t g_bulk_in_toggle = 0;
::hephaestus::hal::usb_host_msc_info g_msc{};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

volatile std::uint32_t& otg(std::uint32_t off)
{
    return reg(k_otg + off);
}

volatile std::uint32_t& hcchar(std::uint8_t ch)
{
    return reg(k_host + 0x100 + static_cast<std::uint32_t>(ch) * 0x20);
}

volatile std::uint32_t& hcint(std::uint8_t ch)
{
    return reg(k_host + 0x108 + static_cast<std::uint32_t>(ch) * 0x20);
}

volatile std::uint32_t& hctsiz(std::uint8_t ch)
{
    return reg(k_host + 0x110 + static_cast<std::uint32_t>(ch) * 0x20);
}

volatile std::uint32_t& fifo(std::uint8_t ch)
{
    return reg(k_otg + 0x1000 + static_cast<std::uint32_t>(ch) * 0x1000);
}

void delay_us(std::uint32_t us)
{
    const std::uint32_t t0 = ::hephaestus::hal::clock_us();
    if (t0 == 0 && us > 1000)
    {
        for (volatile std::uint32_t i = 0; i < us * 50u;)
        {
            i = i + 1;
        }
        return;
    }
    if (t0 == 0)
    {
        for (volatile std::uint32_t i = 0; i < us * 50u;)
        {
            i = i + 1;
        }
        return;
    }
    while ((::hephaestus::hal::clock_us() - t0) < us)
    {
    }
}

bool wait_mask(volatile std::uint32_t& r, std::uint32_t mask, bool set, std::uint32_t timeout_ms)
{
    const std::uint32_t t0 = ::hephaestus::hal::clock_us();
    const std::uint32_t budget = timeout_ms * 1000u;
    std::uint32_t spins = timeout_ms * 20000u + 1u;
    while (spins != 0)
    {
        const bool hit = set ? ((r & mask) != 0) : ((r & mask) == 0);
        if (hit)
        {
            return true;
        }
        if (t0 != 0 && (::hephaestus::hal::clock_us() - t0) > budget)
        {
            return false;
        }
        --spins;
    }
    return false;
}

std::int32_t core_reset()
{
    if (!wait_mask(otg(k_grstctl), k_grstctl_ahbidl, true, 50))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    otg(k_grstctl) |= k_grstctl_csrst;
    if (!wait_mask(otg(k_grstctl), k_grstctl_csrst, false, 50))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

void flush_fifos()
{
    otg(k_grstctl) = k_grstctl_rxfflsh;
    if (!wait_mask(otg(k_grstctl), k_grstctl_rxfflsh, false, 20))
    {
        // The RX flush bit stayed set. The TX flush still runs.
    }
    otg(k_grstctl) = k_grstctl_txfflsh | (0x10U << 6);
    if (!wait_mask(otg(k_grstctl), k_grstctl_txfflsh, false, 20))
    {
        // The TX flush bit stayed set.
    }
}

std::uint32_t halt_channel(std::uint8_t ch)
{
    std::uint32_t c = hcchar(ch);
    if ((c & ((1U << 31) | (1U << 30))) == 0)
    {
        const std::uint32_t ir = hcint(ch);
        hcint(ch) = 0xFFFFFFFFu;
        return ir;
    }
    if ((c & (1U << 31)) != 0)
    {
        c |= (1U << 30) | (1U << 31);
        hcchar(ch) = c;
    }
    const bool is_out = ((c & (1U << 15)) == 0);
    const std::uint32_t t0 = ::hephaestus::hal::clock_us();
    bool flushed_tx = false;
    std::uint32_t spins = 200000u;
    while (spins != 0)
    {
        if ((hcchar(ch) & ((1U << 31) | (1U << 30))) == 0)
        {
            break;
        }
        const std::uint32_t elapsed = (t0 != 0) ? (::hephaestus::hal::clock_us() - t0) : 0u;
        if (is_out && !flushed_tx && (elapsed > 250u || spins < 180000u))
        {
            otg(k_grstctl) = k_grstctl_txfflsh | (0x10U << 6);
            if (!wait_mask(otg(k_grstctl), k_grstctl_txfflsh, false, 5))
            {
                // The TX flush timed out. The channel wait continues.
            }
            flushed_tx = true;
        }
        if (elapsed > 5000u)
        {
            break;
        }
        --spins;
    }
    const std::uint32_t ir = hcint(ch);
    hcint(ch) = 0xFFFFFFFFu;
    return ir;
}

bool wait_np_tx_words(std::uint32_t words, std::uint32_t timeout_ms)
{
    // HNPTXSTS: bits [15:0] = free words in non-periodic Tx FIFO.
    const std::uint32_t t0 = ::hephaestus::hal::clock_us();
    const std::uint32_t budget = timeout_ms * 1000u;
    std::uint32_t spins = timeout_ms * 20000u + 1u;
    while (spins != 0)
    {
        if ((otg(0x2C) & 0xFFFFu) >= words)
        {
            return true;
        }
        if (t0 != 0 && (::hephaestus::hal::clock_us() - t0) > budget)
        {
            return false;
        }
        --spins;
    }
    return false;
}

void write_fifo(std::uint8_t ch, const std::uint8_t* data, std::uint32_t len)
{
    const std::uint32_t words = (len + 3u) / 4u;
    for (std::uint32_t i = 0; i < words; ++i)
    {
        std::uint32_t word = 0;
        const std::uint32_t left = len - i * 4u;
        const std::uint32_t n = left < 4u ? left : 4u;
        std::memcpy(&word, data + i * 4u, n);
        fifo(ch) = word;
        __asm volatile("dsb" ::: "memory");
    }
}

void read_fifo_bytes(std::uint8_t* dst, std::uint32_t len)
{
    const std::uint32_t words = (len + 3u) / 4u;
    for (std::uint32_t i = 0; i < words; ++i)
    {
        const std::uint32_t word = fifo(0);
        const std::uint32_t left = len - i * 4u;
        const std::uint32_t n = left < 4u ? left : 4u;
        if (dst != nullptr)
        {
            std::memcpy(dst + i * 4u, &word, n);
        }
    }
}

void drain_rx()
{
    while ((otg(k_gintsts) & k_gint_rxflvl) != 0)
    {
        const std::uint32_t st = otg(k_grxstsp);
        const std::uint32_t bcnt = (st >> 4) & 0x7FFu;
        const std::uint32_t pktsts = (st >> 17) & 0xFu;
        if (pktsts == 2 && bcnt != 0)
        {
            read_fifo_bytes(nullptr, bcnt);
        }
    }
}

void pump_rx(std::uint8_t ch, bool in, std::uint8_t* data, std::uint32_t pkt_len,
             std::uint32_t& got)
{
    while ((otg(k_gintsts) & k_gint_rxflvl) != 0)
    {
        const std::uint32_t st = otg(k_grxstsp);
        const std::uint32_t chn = st & 0xFu;
        const std::uint32_t bcnt = (st >> 4) & 0x7FFu;
        const std::uint32_t pktsts = (st >> 17) & 0xFu;
        if (pktsts == 2 && bcnt != 0)
        {
            if (chn == ch && in)
            {
                const std::uint32_t room = (pkt_len > got) ? (pkt_len - got) : 0;
                const std::uint32_t take = bcnt < room ? bcnt : room;
                if (data != nullptr && take != 0)
                {
                    read_fifo_bytes(data + got, take);
                }
                if (bcnt > take)
                {
                    read_fifo_bytes(nullptr, bcnt - take);
                }
                got += take;
            }
            else
            {
                read_fifo_bytes(nullptr, bcnt);
            }
        }
    }
}

// Last HCINT seen before a channel timeout (debug).
std::uint32_t g_last_hcint = 0;
std::uint32_t g_last_hcchar = 0;
std::uint32_t g_last_hctsiz = 0;
std::uint32_t g_last_hnptx = 0;
std::uint32_t g_txerr_count = 0;

std::int32_t xfer_packet(std::uint8_t ch, std::uint8_t ep, bool in, std::uint8_t ep_type,
                         std::uint16_t mps, std::uint32_t pid, std::uint8_t* data,
                         std::uint32_t pkt_len, std::uint32_t timeout_ms)
{
    const std::uint32_t halted = halt_channel(ch);
    if (halted != 0u)
    {
        g_last_hcint = halted;
    }
    drain_rx();

    const std::uint32_t t_start = ::hephaestus::hal::clock_us();
    const std::uint32_t total_budget = timeout_ms * 1000u;
    std::uint32_t tx_errs = 0;
    std::uint32_t nak_attempts = 0;

    while (true)
    {
        std::uint32_t got = 0;
        hcint(ch) = 0xFFFFFFFFu;
        reg(k_host + 0x100 + static_cast<std::uint32_t>(ch) * 0x20 + 0x0C) =
            k_hcint_xfrc | k_hcint_chh | k_hcint_stall | k_hcint_nak | k_hcint_ack | k_hcint_txerr |
            k_hcint_bberr | k_hcint_frmor | k_hcint_dterr;
        reg(k_host + 0x018) |= (1U << ch);
        otg(k_gintmsk) |= (1U << 25);

        const std::uint32_t odd_frame = ((reg(k_host + 0x008) & 1U) != 0U) ? 0U : (1U << 29);
        std::uint32_t c = (mps & 0x7FFu) | ((static_cast<std::uint32_t>(ep) & 0xFu) << 11) |
                          (in ? (1U << 15) : 0) |
                          ((static_cast<std::uint32_t>(ep_type) & 3u) << 18) | (1U << 20) |
                          ((static_cast<std::uint32_t>(g_addr) & 0x7Fu) << 22) | odd_frame;
        hcchar(ch) = c;

        // For IN channels in slave mode, ST LL programs XFRSIZ = mps (or 0 for ZLP).
        const std::uint32_t xfer_size =
            in ? ((pkt_len == 0) ? 0u : static_cast<std::uint32_t>(mps)) : pkt_len;
        hctsiz(ch) = (xfer_size & 0x7FFFFu) | (1U << 19) | ((pid & 3u) << 29);

        if (!in && pkt_len != 0 && data != nullptr)
        {
            const std::uint32_t words = (pkt_len + 3u) / 4u;
            if (!wait_np_tx_words(words, 100))
            {
                g_last_hcint = hcint(ch);
                g_last_hcchar = hcchar(ch);
                g_last_hctsiz = hctsiz(ch);
                g_last_hnptx = otg(0x2C);
                return ::hephaestus::hal::error::k_timed_out;
            }
        }

        std::uint32_t primask = 0;
        __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask)::"memory");
        const std::uint32_t gahb = otg(k_gahbcfg);
        otg(k_gahbcfg) = gahb & ~1u;
        hcchar(ch) = (c & ~(1U << 30)) | (1U << 31);
        if (!in && pkt_len != 0 && data != nullptr)
        {
            write_fifo(ch, data, pkt_len);
        }
        otg(k_gahbcfg) = gahb;
        __asm volatile("msr primask, %0" ::"r"(primask) : "memory");

        g_last_hcchar = hcchar(ch);
        g_last_hctsiz = hctsiz(ch);
        g_last_hnptx = otg(0x2C);

        const std::uint32_t t0 = ::hephaestus::hal::clock_us();
        const std::uint32_t pkt_budget = 500u * 1000u;
        std::uint32_t spins = 500u * 40000u + 1u;
        bool done = false;
        constexpr std::uint32_t k_hc_stop_mask = k_hcint_xfrc | k_hcint_stall | k_hcint_nak |
                                                 k_hcint_txerr | k_hcint_bberr | k_hcint_frmor |
                                                 k_hcint_dterr | k_hcint_chh;
        while (spins != 0)
        {
            pump_rx(ch, in, data, pkt_len, got);

            const std::uint32_t ir = hcint(ch);
            g_last_hcint = ir;
            if ((ir & k_hc_stop_mask) != 0)
            {
                done = true;
                break;
            }
            if (t0 != 0 && (::hephaestus::hal::clock_us() - t0) > pkt_budget)
            {
                break;
            }
            --spins;
        }

        pump_rx(ch, in, data, pkt_len, got);
        std::uint32_t ir = hcint(ch);
        g_last_hcchar = hcchar(ch);
        g_last_hctsiz = hctsiz(ch);
        g_last_hnptx = otg(0x2C);
        ir |= halt_channel(ch);
        pump_rx(ch, in, data, pkt_len, got);
        g_last_hcint = ir;

        if (!done && (ir & k_hcint_xfrc) == 0)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
        if ((ir & k_hcint_xfrc) != 0)
        {
            return in ? static_cast<std::int32_t>(got) : static_cast<std::int32_t>(pkt_len);
        }
        if ((ir & (k_hcint_stall | k_hcint_bberr | k_hcint_dterr)) != 0)
        {
            return ::hephaestus::hal::error::k_io;
        }
        if ((ir & k_hcint_txerr) != 0)
        {
            ++g_txerr_count;
            if (++tx_errs >= 32)
            {
                return ::hephaestus::hal::error::k_io;
            }
            delay_us(1000);
        }
        else if ((ir & (k_hcint_nak | k_hcint_frmor)) != 0)
        {
            tx_errs = 0;
            ++nak_attempts;
            delay_us(50);
        }
        else
        {
            delay_us(50);
        }

        if (t_start != 0 && (::hephaestus::hal::clock_us() - t_start) > total_budget)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
        if (t_start == 0 && nak_attempts > timeout_ms * 20u)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
    }
}

std::int32_t channel_xfer(std::uint8_t ch, std::uint8_t ep, bool in, std::uint8_t ep_type,
                          std::uint16_t mps, std::uint32_t pid, std::uint8_t* data,
                          std::uint32_t len, std::uint32_t timeout_ms)
{
    if (len == 0)
    {
        return xfer_packet(ch, ep, in, ep_type, mps, pid, nullptr, 0, timeout_ms);
    }

    std::uint32_t offset = 0;
    std::uint32_t cur_pid = pid;
    while (offset < len)
    {
        const std::uint32_t rem = len - offset;
        const std::uint32_t chunk = (rem > mps) ? mps : rem;
        const std::int32_t rc =
            xfer_packet(ch, ep, in, ep_type, mps, cur_pid,
                        (data != nullptr) ? (data + offset) : nullptr, chunk, timeout_ms);
        if (rc < 0)
        {
            return rc;
        }
        cur_pid = (cur_pid == k_pid_data0) ? k_pid_data1 : k_pid_data0;
        offset += static_cast<std::uint32_t>(rc);
        if (in && static_cast<std::uint32_t>(rc) < chunk)
        {
            break;
        }
    }
    return static_cast<std::int32_t>(offset);
}

std::int32_t control_xfer(const ::hephaestus::hal::usb_setup_packet& setup, void* data,
                          std::uint16_t len)
{
    std::uint8_t setup_bytes[8] = {
        setup.bm_request_type,
        setup.b_request,
        static_cast<std::uint8_t>(setup.w_value),
        static_cast<std::uint8_t>(setup.w_value >> 8),
        static_cast<std::uint8_t>(setup.w_index),
        static_cast<std::uint8_t>(setup.w_index >> 8),
        static_cast<std::uint8_t>(setup.w_length),
        static_cast<std::uint8_t>(setup.w_length >> 8),
    };

    std::int32_t rc =
        channel_xfer(k_ch_ctrl_out, 0, false, 0, g_ep0_mps, k_pid_setup, setup_bytes, 8, 1000);
    if (rc < 0)
    {
        return rc;
    }

    const bool data_in = (setup.bm_request_type & 0x80u) != 0;
    if (len != 0 && data != nullptr)
    {
        if (data_in)
        {
            rc = channel_xfer(k_ch_ctrl_in, 0, true, 0, g_ep0_mps, k_pid_data1,
                              static_cast<std::uint8_t*>(data), len, 1000);
        }
        else
        {
            rc = channel_xfer(k_ch_ctrl_out, 0, false, 0, g_ep0_mps, k_pid_data1,
                              static_cast<std::uint8_t*>(data), len, 1000);
        }
        if (rc < 0)
        {
            return rc;
        }
    }

    if (data_in && len != 0)
    {
        rc = channel_xfer(k_ch_ctrl_out, 0, false, 0, g_ep0_mps, k_pid_data1, nullptr, 0, 1000);
    }
    else
    {
        rc = channel_xfer(k_ch_ctrl_in, 0, true, 0, g_ep0_mps, k_pid_data1, nullptr, 0, 1000);
    }
    return rc < 0 ? rc : ::hephaestus::hal::error::k_ok;
}

bool parse_msc(const std::uint8_t* cfg, std::uint16_t total,
               ::hephaestus::hal::usb_host_msc_info* info)
{
    std::uint16_t i = 0;
    bool iface_ok = false;
    info->bulk_in_ep = 0;
    info->bulk_out_ep = 0;
    while (i + 2 <= total)
    {
        const std::uint8_t len = cfg[i];
        const std::uint8_t type = cfg[i + 1];
        if (len < 2 || i + len > total)
        {
            break;
        }
        if (type == 4 && len >= 9)
        {
            iface_ok =
                (cfg[i + 5] == k_msc_class && cfg[i + 6] == k_msc_scsi && cfg[i + 7] == k_msc_bot);
            info->interface = cfg[i + 2];
        }
        else if (type == 5 && len >= 7 && iface_ok)
        {
            const std::uint8_t addr = cfg[i + 2];
            const std::uint8_t attr = cfg[i + 3];
            const std::uint16_t mps = static_cast<std::uint16_t>(cfg[i + 4]) |
                                      (static_cast<std::uint16_t>(cfg[i + 5]) << 8);
            if ((attr & 0x03u) == 0x02u)
            {
                if ((addr & 0x80u) != 0)
                {
                    info->bulk_in_ep = addr & 0x0Fu;
                    info->bulk_in_max_packet = mps;
                }
                else
                {
                    info->bulk_out_ep = addr & 0x0Fu;
                    info->bulk_out_max_packet = mps;
                }
            }
        }
        i = static_cast<std::uint16_t>(i + len);
    }
    return info->bulk_in_ep != 0 && info->bulk_out_ep != 0;
}

void init_pins()
{
    ::hephaestus::hal::rcc_enable_gpio_clock(::hephaestus::hal::gpio_port::A);
    ::hephaestus::hal::gpio_config pin{};
    pin.port = ::hephaestus::hal::gpio_port::A;
    pin.pin = 11;
    pin.mode = ::hephaestus::hal::pin_mode::alternate_function;
    pin.pull = ::hephaestus::hal::pull_mode::none;
    pin.speed = ::hephaestus::hal::output_speed::very_high;
    pin.alternate_function = 10;
    ::hephaestus::hal::gpio_init(pin);
    pin.pin = 12;
    ::hephaestus::hal::gpio_init(pin);
}

std::int32_t enable_usb33()
{
    // LQFP176 has VDD33USB; FK743 supplies it from the 3.3 V rail, so the
    // internal USB regulator stays off. USB33RDY is not always set with an
    // external VDD33USB (ST community / RM0433) -- do not hard-fail on it.
    // PWR_CR3 is at +0x0C (CR2 is +0x08) -- USB33DEN lives only in CR3.
    std::uint32_t cr3 = reg(k_pwr + 0x0C);
    cr3 |= (1U << 24);  // USB33DEN
    cr3 &= ~(1U << 25); // USBREGEN off (external VDD33USB)
    reg(k_pwr + 0x0C) = cr3;
    if (!wait_mask(reg(k_pwr + 0x0C), (1U << 26), true, 50))
    {
        // USB33RDY is not reliable with an external VDD33USB. Do not fail the enable.
    }
    return ::hephaestus::hal::error::k_ok;
}

void write_hprt(std::uint32_t set_bits, std::uint32_t clear_bits)
{
    // HPRT mixes rw and rc_w1 bits; never write 1 to W1C/PENA unless intended.
    std::uint32_t hprt = reg(k_host + k_hprt);
    hprt &= ~(k_hprt_w1c | k_hprt_pena | clear_bits);
    hprt |= set_bits;
    reg(k_host + k_hprt) = hprt;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_host_init()
{
    usb_host_stop();
    const std::int32_t usb33 = enable_usb33();
    if (usb33 != ::hephaestus::hal::error::k_ok)
    {
        return usb33;
    }

    rcc_enable_usb_fs_clock();
    rcc_reset_peripheral(0x80, 27); // AHB1RSTR.USB2OTGFSRST
    [[maybe_unused]] const std::uint32_t clock_sync = otg(k_gahbcfg);
    init_pins();

    // Match ST USB_CoreInit / SetCurrentMode / host_init for embedded FS PHY.
    otg(k_gahbcfg) = 0;
    otg(k_gusbcfg) |= k_gusbcfg_physel;
    const std::int32_t rst = core_reset();
    if (rst != ::hephaestus::hal::error::k_ok)
    {
        rcc_disable_usb_fs_clock();
        return ::hephaestus::hal::error::k_again; // core soft-reset timed out
    }

    // Activate transceiver (PWRDWN=1 means PHY on). No VBDEN: PA9 is USART1.
    std::uint32_t gccfg = otg(k_gccfg);
    gccfg |= k_gccfg_pwrdwn;
    gccfg &= ~k_gccfg_vbden;
    otg(k_gccfg) = gccfg;

    // Force host mode (ST USB_SetCurrentMode).
    std::uint32_t gusbcfg = otg(k_gusbcfg);
    gusbcfg |= k_gusbcfg_physel | k_gusbcfg_fhmod;
    gusbcfg &= ~k_gusbcfg_fdmod;
    otg(k_gusbcfg) = gusbcfg;
    delay_us(50000);
    if ((otg(k_gintsts) & k_gintsts_cmod_host) == 0)
    {
        rcc_disable_usb_fs_clock();
        return ::hephaestus::hal::error::k_timed_out; // never entered host mode
    }

    // ST USB_HostInit: ungated PHY clock after mode select.
    otg(0xE00) = 0; // PCGCCTL
    otg(k_gccfg) &= ~k_gccfg_vbden;

    // No VBDEN (PA9 = USART1). Force A-session / VBUS-valid so the host
    // state machine runs without a VBUS sense pin.
    otg(k_gotgctl) |=
        k_gotgctl_vbvaloen | k_gotgctl_vbvaloval | k_gotgctl_avaloen | k_gotgctl_avaloval;

    // USB2_OTG_FS has 1.25 KB FIFO RAM = 320 x 32-bit words.
    otg(k_grxfsiz) = 128;
    otg(k_hnptxfsiz) = (96U << 16) | 128U;
    otg(k_hptxfsiz) = (96U << 16) | 224U;
    flush_fifos();

    reg(k_host + k_hcfg) = 1; // FSLSPCLKSEL = 48 MHz
    reg(k_host + k_hfir) = 48000;
    // FS turnaround (GUSBCFG.TRDT) for ~200 MHz HCLK -- ST table uses 9.
    std::uint32_t trdt = otg(k_gusbcfg);
    trdt &= ~(0xFu << 10);
    trdt |= (9U << 10);
    otg(k_gusbcfg) = trdt;

    otg(k_gintsts) = 0xFFFFFFFFu;
    otg(k_gintmsk) = (1U << 25) | (1U << 24) | (1U << 3); // HCIM | PRTIM | SOF
    otg(k_gahbcfg) = 1; // GINT -- unblock host interrupt path / scheduler

    write_hprt(k_hprt_pppwr, 0);
    delay_us(200000); // device attach debounce after VBUS present

    g_ready = true;
    g_present = false;
    g_addr = 0;
    g_ep0_mps = 64;
    g_bulk_out_toggle = 0;
    g_bulk_in_toggle = 0;
    g_msc = {};
    return ::hephaestus::hal::error::k_ok;
}

void usb_host_stop()
{
    if (g_ready)
    {
        std::uint32_t hprt = reg(k_host + k_hprt);
        hprt &= ~(k_hprt_pppwr | k_hprt_w1c);
        reg(k_host + k_hprt) = hprt;
        rcc_disable_usb_fs_clock();
    }
    g_ready = false;
    g_present = false;
    g_addr = 0;
}

std::int32_t usb_host_wait_device(std::uint32_t timeout_ms)
{
    if (!g_ready)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const std::uint32_t t0 = clock_us();
    const std::uint32_t budget = timeout_ms * 1000u;
    std::uint32_t spins = timeout_ms * 20000u + 1u;
    bool saw = false;
    while (spins != 0)
    {
        const std::uint32_t hprt = reg(k_host + k_hprt);
        // PCSTS stays set while a device is attached; PCDET is a one-shot W1C.
        if ((hprt & (k_hprt_pcsts | k_hprt_pcdet | k_hprt_pen)) != 0)
        {
            saw = true;
            break;
        }
        if (t0 != 0 && (clock_us() - t0) > budget)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
        --spins;
    }
    if (!saw)
    {
        return ::hephaestus::hal::error::k_timed_out;
    }

    write_hprt(k_hprt_pcdet, 0); // clear PCDET (rc_w1)
    delay_us(15000);

    write_hprt(k_hprt_prst | k_hprt_pppwr, 0);
    delay_us(50000); // reset signaling
    write_hprt(k_hprt_pppwr, k_hprt_prst);
    delay_us(100000); // recovery before first SETUP

    // Clear port-enable change after reset completes.
    write_hprt(k_hprt_pcenchng, 0);

    if ((reg(k_host + k_hprt) & k_hprt_pena) == 0)
    {
        return ::hephaestus::hal::error::k_io;
    }
    // Ensure FS PHY clock / frame interval after speed is known.
    reg(k_host + k_hcfg) = (reg(k_host + k_hcfg) & ~3u) | 1u;
    reg(k_host + k_hfir) = 48000;

    g_present = true;
    g_addr = 0;
    g_ep0_mps = 8;
    g_txerr_count = 0;
    return ::hephaestus::hal::error::k_ok;
}

bool usb_host_device_present()
{
    return g_present;
}

// ── enumerate ────────────────────────────────────────────────
std::int32_t usb_host_enumerate_msc(usb_host_msc_info* info)
{
    if (info == nullptr || !g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint8_t dev[18]{};
    usb_setup_packet setup{};
    setup.bm_request_type = 0x80;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8;
    setup.w_length = 8;
    std::int32_t rc = control_xfer(setup, dev, 8);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }
    g_ep0_mps = dev[7] == 0 ? 64 : dev[7];

    setup = {};
    setup.b_request = k_req_set_address;
    setup.w_value = 1;
    rc = control_xfer(setup, nullptr, 0);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }
    delay_us(2000);
    g_addr = 1;

    setup = {};
    setup.bm_request_type = 0x80;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8;
    setup.w_length = 18;
    rc = control_xfer(setup, dev, 18);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }

    std::uint8_t cfg_head[9]{};
    setup.w_value = static_cast<std::uint16_t>(k_desc_config) << 8;
    setup.w_length = 9;
    rc = control_xfer(setup, cfg_head, 9);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }
    const std::uint16_t total =
        static_cast<std::uint16_t>(cfg_head[2]) | (static_cast<std::uint16_t>(cfg_head[3]) << 8);
    if (total < 9 || total > 256)
    {
        return ::hephaestus::hal::error::k_io;
    }
    std::uint8_t cfg[256]{};
    setup.w_length = total;
    rc = control_xfer(setup, cfg, total);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }

    usb_host_msc_info parsed{};
    parsed.address = g_addr;
    parsed.configuration = cfg[5] == 0 ? 1 : cfg[5];
    parsed.ep0_max_packet = g_ep0_mps;
    if (!parse_msc(cfg, total, &parsed))
    {
        return ::hephaestus::hal::error::k_no_sys;
    }

    setup = {};
    setup.b_request = k_req_set_configuration;
    setup.w_value = parsed.configuration;
    rc = control_xfer(setup, nullptr, 0);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }

    g_msc = parsed;
    g_bulk_out_toggle = 0;
    g_bulk_in_toggle = 0;
    *info = parsed;
    return ::hephaestus::hal::error::k_ok;
}

// ── transfer ─────────────────────────────────────────────────
std::int32_t usb_host_control(const usb_setup_packet& setup, void* data, std::uint16_t len)
{
    if (!g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return control_xfer(setup, data, len);
}

std::int32_t usb_host_bulk_out(std::uint8_t ep, const void* data, std::uint32_t len)
{
    if (!g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint16_t mps = g_msc.bulk_out_max_packet == 0 ? 64 : g_msc.bulk_out_max_packet;
    const std::uint32_t pid = g_bulk_out_toggle ? k_pid_data1 : k_pid_data0;
    std::int32_t rc =
        channel_xfer(k_ch_bulk_out, ep, false, 2, mps, pid,
                     const_cast<std::uint8_t*>(static_cast<const std::uint8_t*>(data)), len, 10000);
    if (rc >= 0)
    {
        const std::uint32_t pkts = (len == 0) ? 1u : ((len + mps - 1u) / mps);
        if ((pkts & 1u) != 0)
        {
            g_bulk_out_toggle ^= 1u;
        }
    }
    return rc;
}

std::int32_t usb_host_bulk_in(std::uint8_t ep, void* data, std::uint32_t len)
{
    if (!g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint16_t mps = g_msc.bulk_in_max_packet == 0 ? 64 : g_msc.bulk_in_max_packet;
    const std::uint32_t pid = g_bulk_in_toggle ? k_pid_data1 : k_pid_data0;
    std::int32_t rc = channel_xfer(k_ch_bulk_in, ep, true, 2, mps, pid,
                                   static_cast<std::uint8_t*>(data), len, 10000);
    if (rc >= 0)
    {
        const std::uint32_t got = static_cast<std::uint32_t>(rc);
        const std::uint32_t pkts = (got == 0) ? 1u : ((got + mps - 1u) / mps);
        if ((pkts & 1u) != 0)
        {
            g_bulk_in_toggle ^= 1u;
        }
    }
    return rc;
}

// ── debug ────────────────────────────────────────────────────
std::uint32_t usb_host_debug_hprt()
{
    if (!g_ready)
    {
        return 0;
    }
    return reg(k_host + k_hprt);
}

std::uint32_t usb_host_debug_hcint(std::uint8_t ch)
{
    if (ch == 0)
    {
        return g_last_hcint;
    }
    if (ch == 1)
    {
        return g_last_hcchar;
    }
    if (ch == 2)
    {
        return g_last_hctsiz;
    }
    if (ch == 3)
    {
        return g_last_hnptx;
    }
    if (!g_ready || ch > 7)
    {
        return 0;
    }
    return hcint(ch);
}

std::uint32_t usb_host_debug_hfnum()
{
    if (!g_ready)
    {
        return 0;
    }
    return reg(k_host + 0x008); // HFNUM
}
} // namespace hal
} // namespace hephaestus
