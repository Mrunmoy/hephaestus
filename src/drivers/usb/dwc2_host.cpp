// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_dwc2.hpp"
#include "hephaestus/drivers/usb_msc_legacy.hpp"

#include <cstdint>
#include <cstring>

namespace hephaestus
{
namespace drivers
{
namespace
{

constexpr std::uint32_t k_gotgctl = 0x000U;
constexpr std::uint32_t k_gahbcfg = 0x008U;
constexpr std::uint32_t k_gusbcfg = 0x00CU;
constexpr std::uint32_t k_grstctl = 0x010U;
constexpr std::uint32_t k_gintsts = 0x014U;
constexpr std::uint32_t k_gintmsk = 0x018U;
constexpr std::uint32_t k_grxstsp = 0x020U;
constexpr std::uint32_t k_grxfsiz = 0x024U;
constexpr std::uint32_t k_hnptxfsiz = 0x028U;
constexpr std::uint32_t k_hnptxsts = 0x02CU;
constexpr std::uint32_t k_gccfg = 0x038U;
constexpr std::uint32_t k_hptxfsiz = 0x100U;

constexpr std::uint32_t k_host_offset = 0x400U;
constexpr std::uint32_t k_hcfg = 0x000U;
constexpr std::uint32_t k_hfir = 0x004U;
constexpr std::uint32_t k_hfnum = 0x008U;
constexpr std::uint32_t k_hprt = 0x040U;
constexpr std::uint32_t k_hc_base = 0x100U;
constexpr std::uint32_t k_hc_stride = 0x20U;
constexpr std::uint32_t k_hcchar = 0x00U;
constexpr std::uint32_t k_hcint = 0x08U;
constexpr std::uint32_t k_hcintmsk = 0x0CU;
constexpr std::uint32_t k_hctsiz = 0x10U;

constexpr std::uint32_t k_grstctl_csrst = 1U << 0U;
constexpr std::uint32_t k_grstctl_rxfflsh = 1U << 4U;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5U;
constexpr std::uint32_t k_grstctl_txf_all = 0x10U << 6U;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31U;

constexpr std::uint32_t k_gusbcfg_physel = 1U << 6U;
constexpr std::uint32_t k_gusbcfg_fhmod = 1U << 29U;
constexpr std::uint32_t k_gusbcfg_fdmod = 1U << 30U;

constexpr std::uint32_t k_gccfg_pwrdwn = 1U << 16U;
constexpr std::uint32_t k_gccfg_vbden = 1U << 21U;

constexpr std::uint32_t k_gotgctl_bvaloen = 1U << 6U;
constexpr std::uint32_t k_gotgctl_bvaloval = 1U << 7U;
constexpr std::uint32_t k_gotgctl_avaloen = 1U << 4U;
constexpr std::uint32_t k_gotgctl_avaloval = 1U << 5U;
constexpr std::uint32_t k_gintsts_cmod_host = 1U << 0U;
constexpr std::uint32_t k_gintsts_rxflvl = 1U << 4U;

constexpr std::uint32_t k_hprt_pcsts = 1U << 0U;
constexpr std::uint32_t k_hprt_pcdet = 1U << 1U;
constexpr std::uint32_t k_hprt_pena = 1U << 2U;
constexpr std::uint32_t k_hprt_pcenchng = 1U << 3U;
constexpr std::uint32_t k_hprt_pocchng = 1U << 5U;
constexpr std::uint32_t k_hprt_prst = 1U << 8U;
constexpr std::uint32_t k_hprt_pppwr = 1U << 12U;
constexpr std::uint32_t k_hprt_w1c = k_hprt_pcdet | k_hprt_pcenchng | k_hprt_pocchng;

constexpr std::uint32_t k_hcchar_epdir_in = 1U << 15U;
constexpr std::uint32_t k_hcchar_chdis = 1U << 30U;
constexpr std::uint32_t k_hcchar_chena = 1U << 31U;

constexpr std::uint32_t k_hcint_xfrc = 1U << 0U;
constexpr std::uint32_t k_hcint_chh = 1U << 1U;
constexpr std::uint32_t k_hcint_stall = 1U << 3U;
constexpr std::uint32_t k_hcint_nak = 1U << 4U;
constexpr std::uint32_t k_hcint_ack = 1U << 5U;
constexpr std::uint32_t k_hcint_txerr = 1U << 7U;
constexpr std::uint32_t k_hcint_bberr = 1U << 8U;
constexpr std::uint32_t k_hcint_frmor = 1U << 9U;
constexpr std::uint32_t k_hcint_dterr = 1U << 10U;

constexpr std::uint32_t k_pid_data0 = 0U;
constexpr std::uint32_t k_pid_data1 = 2U;
constexpr std::uint32_t k_pid_setup = 3U;

constexpr std::uint8_t k_ch_ctrl_out = 0U;
constexpr std::uint8_t k_ch_ctrl_in = 1U;
constexpr std::uint8_t k_ch_bulk_out = 2U;
constexpr std::uint8_t k_ch_bulk_in = 3U;

constexpr std::uint8_t k_req_get_descriptor = 6U;
constexpr std::uint8_t k_req_set_address = 5U;
constexpr std::uint8_t k_req_set_configuration = 9U;
constexpr std::uint8_t k_desc_device = 1U;
constexpr std::uint8_t k_desc_config = 2U;
} // namespace

std::uint32_t dwc2_host::read_otg(std::uint32_t off) const noexcept
{
    return (m_env.bus != nullptr) ? m_env.bus->read32(m_desc.otg_base, off) : 0U;
}

void dwc2_host::write_otg(std::uint32_t off, std::uint32_t val) const noexcept
{
    if (m_env.bus != nullptr)
    {
        m_env.bus->write32(m_desc.otg_base, off, val);
    }
}

std::uint32_t dwc2_host::read_host(std::uint32_t off) const noexcept
{
    return read_otg(k_host_offset + off);
}

void dwc2_host::write_host(std::uint32_t off, std::uint32_t val) const noexcept
{
    write_otg(k_host_offset + off, val);
}

std::uint32_t dwc2_host::read_ch(std::uint8_t ch, std::uint32_t off) const noexcept
{
    return read_host(k_hc_base + (static_cast<std::uint32_t>(ch) * k_hc_stride) + off);
}

void dwc2_host::write_ch(std::uint8_t ch, std::uint32_t off, std::uint32_t val) const noexcept
{
    write_host(k_hc_base + (static_cast<std::uint32_t>(ch) * k_hc_stride) + off, val);
}

std::uint32_t dwc2_host::read_fifo(std::uint8_t ch) const noexcept
{
    return read_otg(0x1000U + (static_cast<std::uint32_t>(ch) * 0x1000U));
}

void dwc2_host::write_fifo(std::uint8_t ch, std::uint32_t val) const noexcept
{
    write_otg(0x1000U + (static_cast<std::uint32_t>(ch) * 0x1000U), val);
}

void dwc2_host::delay_us(std::uint32_t us) const noexcept
{
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(us);
    }
}

bool dwc2_host::wait_reg_mask(std::uint32_t off, std::uint32_t mask, bool set) const noexcept
{
    if (m_env.bus == nullptr)
    {
        return false;
    }
    for (std::uint32_t i = 0U; i < m_desc.reset_timeout_loops; ++i)
    {
        const std::uint32_t v = m_env.bus->read32(m_desc.otg_base, off);
        if (set ? ((v & mask) == mask) : ((v & mask) == 0U))
        {
            return true;
        }
    }
    return false;
}

std::int32_t dwc2_host::core_reset() const noexcept
{
    if (!wait_reg_mask(k_grstctl, k_grstctl_ahbidl, true))
    {
        return hal::error::k_timed_out;
    }
    write_otg(k_grstctl, read_otg(k_grstctl) | k_grstctl_csrst);
    if (!wait_reg_mask(k_grstctl, k_grstctl_csrst, false))
    {
        return hal::error::k_timed_out;
    }
    delay_us(100U);
    return hal::error::k_ok;
}

void dwc2_host::flush_fifos() const noexcept
{
    write_otg(k_grstctl, k_grstctl_txf_all | k_grstctl_txfflsh);
    [[maybe_unused]] const bool tx_done = wait_reg_mask(k_grstctl, k_grstctl_txfflsh, false);
    write_otg(k_grstctl, k_grstctl_rxfflsh);
    [[maybe_unused]] const bool rx_done = wait_reg_mask(k_grstctl, k_grstctl_rxfflsh, false);
}

void dwc2_host::write_hprt(std::uint32_t set_bits, std::uint32_t clear_bits) const noexcept
{
    std::uint32_t hprt = read_host(k_hprt);
    hprt &= ~(k_hprt_w1c | k_hprt_pena | clear_bits);
    hprt |= set_bits;
    write_host(k_hprt, hprt);
}

void dwc2_host::halt_channel(std::uint8_t ch) const noexcept
{
    const std::uint32_t hcchar = read_ch(ch, k_hcchar);
    write_ch(ch, k_hcchar, hcchar | k_hcchar_chena | k_hcchar_chdis);
    for (std::uint32_t i = 0U; i < 10000U; ++i)
    {
        if ((read_ch(ch, k_hcchar) & k_hcchar_chena) == 0U)
        {
            break;
        }
    }
    write_ch(ch, k_hcint, 0xFFFFFFFFU);
}

std::int32_t dwc2_host::channel_xfer_once(std::uint8_t ch, std::uint8_t ep, bool in,
                                          std::uint8_t ep_type, std::uint16_t mps,
                                          std::uint32_t pid, std::uint8_t* data, std::uint32_t len,
                                          std::uint32_t timeout_ms) noexcept
{
    const std::uint32_t eff_mps = mps == 0U ? 64U : mps;
    const std::uint32_t pkts = len == 0U ? 1U : ((len + eff_mps - 1U) / eff_mps);
    const std::uint32_t req_words = (len + 3U) / 4U;

    halt_channel(ch);
    write_ch(ch, k_hcintmsk, 0x7FFU);
    write_ch(ch, k_hctsiz, (pid << 29U) | (pkts << 19U) | (len & 0x7FFFFU));

    std::uint32_t hcchar = (static_cast<std::uint32_t>(m_addr) << 22U) | (1U << 20U) |
                           (static_cast<std::uint32_t>(ep_type) << 18U) |
                           (static_cast<std::uint32_t>(ep) << 11U) | (eff_mps & 0x7FFU);
    if (in)
    {
        hcchar |= k_hcchar_epdir_in;
    }

    m_last_hcchar = hcchar | k_hcchar_chena;
    m_last_hctsiz = read_ch(ch, k_hctsiz);
    m_last_hnptx = read_otg(k_hnptxsts);
    write_ch(ch, k_hcchar, hcchar | k_hcchar_chena);

    if (!in && len > 0U && data != nullptr)
    {
        // The non-periodic FIFO is smaller than a 512-byte bulk packet. Fill
        // only the words HNPTXSTS currently has free.
        std::uint32_t written = 0U;
        std::uint32_t waited = 0U;
        while (written < req_words)
        {
            const std::uint32_t sts = read_otg(k_hnptxsts);
            const std::uint32_t free_words = sts & 0xFFFFU;
            const std::uint32_t queue_space = (sts >> 16U) & 0xFFU;
            if (free_words == 0U || queue_space == 0U)
            {
                if (++waited > 20000U)
                {
                    halt_channel(ch);
                    return hal::error::k_timed_out;
                }
                continue;
            }
            const std::uint32_t chunk =
                free_words < (req_words - written) ? free_words : (req_words - written);
            for (std::uint32_t i = 0U; i < chunk; ++i)
            {
                std::uint32_t word = 0U;
                const std::uint32_t index = written + i;
                const std::uint32_t rem = len - (index * 4U);
                std::memcpy(&word, data + (static_cast<std::size_t>(index) * 4U),
                            rem < 4U ? rem : 4U);
                write_fifo(ch, word);
            }
            written += chunk;
        }
    }

    std::uint32_t rx_off = 0U;
    const std::uint64_t t0 = m_env.clock != nullptr ? m_env.clock->now_us() : 0U;
    const std::uint64_t budget = static_cast<std::uint64_t>(timeout_ms) * 1000U;
    std::uint64_t spins = static_cast<std::uint64_t>(timeout_ms) * 20000ULL + 1ULL;
    if (spins > 2000000ULL)
    {
        spins = 2000000ULL;
    }
    while (spins != 0U)
    {
        if (in && (read_otg(k_gintsts) & k_gintsts_rxflvl) != 0U)
        {
            const std::uint32_t st = read_otg(k_grxstsp);
            const std::uint8_t st_ch = static_cast<std::uint8_t>(st & 0xFU);
            const std::uint32_t bcnt = (st >> 4U) & 0x7FFU;
            const std::uint32_t pktsts = (st >> 17U) & 0xFU;
            const std::uint32_t words = (bcnt + 3U) / 4U;
            if (pktsts == 2U && st_ch == ch && data != nullptr)
            {
                for (std::uint32_t i = 0U; i < words; ++i)
                {
                    const std::uint32_t w = read_fifo(0U);
                    if (rx_off < len)
                    {
                        const std::uint32_t avail = len - rx_off;
                        const std::uint32_t copy = avail < 4U ? avail : 4U;
                        const std::uint32_t pkt_rem = bcnt - (i * 4U);
                        std::memcpy(data + rx_off, &w, copy < pkt_rem ? copy : pkt_rem);
                    }
                    rx_off += 4U;
                }
            }
            else
            {
                for (std::uint32_t i = 0U; i < words; ++i)
                {
                    [[maybe_unused]] const std::uint32_t dummy = read_fifo(0U);
                }
            }
            continue;
        }

        const std::uint32_t hcint = read_ch(ch, k_hcint);
        m_last_hcint = hcint;
        if ((hcint & k_hcint_xfrc) != 0U)
        {
            halt_channel(ch);
            if (!in)
            {
                return static_cast<std::int32_t>(len);
            }
            const std::uint32_t left = read_ch(ch, k_hctsiz) & 0x7FFFFU;
            const std::uint32_t got = left <= len ? (len - left) : len;
            return static_cast<std::int32_t>(got);
        }
        if ((hcint & k_hcint_stall) != 0U)
        {
            halt_channel(ch);
            return hal::error::k_perm;
        }
        if ((hcint & (k_hcint_bberr | k_hcint_dterr | k_hcint_frmor)) != 0U)
        {
            halt_channel(ch);
            return hal::error::k_io;
        }
        if ((hcint & k_hcint_txerr) != 0U)
        {
            ++m_txerr_count;
            halt_channel(ch);
            return hal::error::k_again;
        }
        if ((hcint & k_hcint_nak) != 0U)
        {
            write_ch(ch, k_hcint, k_hcint_nak | k_hcint_chh);
            write_ch(ch, k_hcchar, hcchar | k_hcchar_chena);
            continue;
        }
        if ((hcint & k_hcint_ack) != 0U)
        {
            write_ch(ch, k_hcint, k_hcint_ack);
        }
        if ((hcint & k_hcint_chh) != 0U)
        {
            write_ch(ch, k_hcint, k_hcint_chh);
        }
        if (m_env.clock != nullptr && t0 != 0U && (m_env.clock->now_us() - t0) > budget)
        {
            halt_channel(ch);
            return hal::error::k_timed_out;
        }
        --spins;
    }

    halt_channel(ch);
    return hal::error::k_timed_out;
}

std::int32_t dwc2_host::channel_xfer(std::uint8_t ch, std::uint8_t ep, bool in,
                                     std::uint8_t ep_type, std::uint16_t mps, std::uint32_t pid,
                                     std::uint8_t* data, std::uint32_t len,
                                     std::uint32_t timeout_ms) noexcept
{
    for (std::uint32_t attempt = 0U; attempt < 5U; ++attempt)
    {
        const std::int32_t rc =
            channel_xfer_once(ch, ep, in, ep_type, mps, pid, data, len, timeout_ms);
        if (rc != hal::error::k_again)
        {
            return rc;
        }
        delay_us(2000U);
    }
    return hal::error::k_io;
}

std::int32_t dwc2_host::control_xfer(const hal::usb_setup_packet& setup, void* data,
                                     std::uint16_t len) noexcept
{
    std::uint8_t pkt[8] = {
        setup.bm_request_type,
        setup.b_request,
        static_cast<std::uint8_t>(setup.w_value),
        static_cast<std::uint8_t>(setup.w_value >> 8U),
        static_cast<std::uint8_t>(setup.w_index),
        static_cast<std::uint8_t>(setup.w_index >> 8U),
        static_cast<std::uint8_t>(setup.w_length),
        static_cast<std::uint8_t>(setup.w_length >> 8U),
    };
    std::int32_t rc =
        channel_xfer(k_ch_ctrl_out, 0U, false, 0U, m_ep0_mps, k_pid_setup, pkt, 8U, 1000U);
    if (rc < 0)
    {
        return rc;
    }

    const bool data_in = (setup.bm_request_type & 0x80U) != 0U;
    if (len != 0U && data != nullptr)
    {
        rc = channel_xfer(data_in ? k_ch_ctrl_in : k_ch_ctrl_out, 0U, data_in, 0U, m_ep0_mps,
                          k_pid_data1, static_cast<std::uint8_t*>(data), len, 1000U);
        if (rc < 0)
        {
            return rc;
        }
    }

    if (data_in && len != 0U)
    {
        rc = channel_xfer(k_ch_ctrl_out, 0U, false, 0U, m_ep0_mps, k_pid_data1, nullptr, 0U, 1000U);
    }
    else
    {
        rc = channel_xfer(k_ch_ctrl_in, 0U, true, 0U, m_ep0_mps, k_pid_data1, nullptr, 0U, 1000U);
    }
    return rc < 0 ? rc : hal::error::k_ok;
}

std::int32_t dwc2_host::init() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    stop();

    const std::int32_t prep = m_hooks.enable_clocks_and_pins(*m_env.bus, m_env.clocks);
    if (prep != hal::error::k_ok)
    {
        return prep;
    }
    [[maybe_unused]] const std::uint32_t clock_sync = read_otg(k_gahbcfg);

    write_otg(k_gahbcfg, 0U);
    write_otg(k_gusbcfg, read_otg(k_gusbcfg) | k_gusbcfg_physel);
    if (core_reset() != hal::error::k_ok)
    {
        m_hooks.disable_clocks(m_env.clocks);
        return hal::error::k_again;
    }

    std::uint32_t gccfg = read_otg(k_gccfg) | k_gccfg_pwrdwn;
    if (m_desc.vbus_model == dwc2_vbus_model::h7_vbden)
    {
        gccfg &= ~k_gccfg_vbden;
    }
    write_otg(k_gccfg, gccfg);

    std::uint32_t gusbcfg = read_otg(k_gusbcfg);
    gusbcfg |= k_gusbcfg_physel | k_gusbcfg_fhmod;
    gusbcfg &= ~k_gusbcfg_fdmod;
    write_otg(k_gusbcfg, gusbcfg);
    delay_us(50000U);
    if ((read_otg(k_gintsts) & k_gintsts_cmod_host) == 0U)
    {
        m_hooks.disable_clocks(m_env.clocks);
        return hal::error::k_timed_out;
    }

    write_otg(0xE00U, 0U); // PCGCCTL
    if (m_desc.vbus_model == dwc2_vbus_model::h7_vbden)
    {
        write_otg(k_gccfg, read_otg(k_gccfg) & ~k_gccfg_vbden);
        write_otg(k_gotgctl, read_otg(k_gotgctl) | k_gotgctl_bvaloen | k_gotgctl_bvaloval |
                                 k_gotgctl_avaloen | k_gotgctl_avaloval);
    }

    write_otg(k_grxfsiz, m_desc.rx_fifo_words);
    write_otg(k_hnptxfsiz,
              (static_cast<std::uint32_t>(m_desc.nptx_fifo_words) << 16U) | m_desc.rx_fifo_words);
    const std::uint32_t ptx_start =
        static_cast<std::uint32_t>(m_desc.rx_fifo_words) + m_desc.nptx_fifo_words;
    write_otg(k_hptxfsiz, (static_cast<std::uint32_t>(m_desc.ptx_fifo_words) << 16U) | ptx_start);
    flush_fifos();

    write_host(k_hcfg, 1U);
    write_host(k_hfir, m_desc.hfir);
    std::uint32_t trdt = read_otg(k_gusbcfg);
    trdt &= ~(0xFU << 10U);
    trdt |= (m_desc.trdt << 10U);
    write_otg(k_gusbcfg, trdt);

    write_otg(k_gintsts, 0xFFFFFFFFU);
    write_otg(k_gintmsk, (1U << 25U) | (1U << 24U) | (1U << 3U));
    write_otg(k_gahbcfg, 1U);

    write_hprt(k_hprt_pppwr, 0U);
    delay_us(200000U);

    m_ready = true;
    m_present = false;
    m_addr = 0U;
    m_ep0_mps = 64U;
    m_bulk_out_toggle = 0U;
    m_bulk_in_toggle = 0U;
    m_msc = {};
    return hal::error::k_ok;
}

void dwc2_host::stop() noexcept
{
    if (m_ready)
    {
        std::uint32_t hprt = read_host(k_hprt);
        hprt &= ~(k_hprt_pppwr | k_hprt_w1c);
        write_host(k_hprt, hprt);
        m_hooks.disable_clocks(m_env.clocks);
    }
    m_ready = false;
    m_present = false;
    m_addr = 0U;
}

std::int32_t dwc2_host::wait_device(std::uint32_t timeout_ms) noexcept
{
    if (!m_ready)
    {
        return hal::error::k_invalid;
    }

    const std::uint64_t t0 = m_env.clock != nullptr ? m_env.clock->now_us() : 0U;
    const std::uint64_t budget = static_cast<std::uint64_t>(timeout_ms) * 1000U;
    std::uint64_t spins = static_cast<std::uint64_t>(timeout_ms) * 20000ULL + 1ULL;
    if (spins > 2000000ULL)
    {
        spins = 2000000ULL;
    }
    bool saw = false;
    while (spins != 0U)
    {
        const std::uint32_t hprt = read_host(k_hprt);
        if ((hprt & (k_hprt_pcsts | k_hprt_pcdet | k_hprt_pena)) != 0U)
        {
            saw = true;
            break;
        }
        if (m_env.clock != nullptr && t0 != 0U && (m_env.clock->now_us() - t0) > budget)
        {
            return hal::error::k_timed_out;
        }
        --spins;
    }
    if (!saw)
    {
        return hal::error::k_timed_out;
    }

    write_hprt(k_hprt_pcdet, 0U);
    delay_us(15000U);
    write_hprt(k_hprt_prst | k_hprt_pppwr, 0U);
    delay_us(50000U);
    write_hprt(k_hprt_pppwr, k_hprt_prst);
    delay_us(100000U);
    write_hprt(k_hprt_pcenchng, 0U);

    if ((read_host(k_hprt) & k_hprt_pena) == 0U)
    {
        return hal::error::k_io;
    }
    write_host(k_hcfg, (read_host(k_hcfg) & ~3U) | 1U);
    write_host(k_hfir, m_desc.hfir);

    m_present = true;
    m_addr = 0U;
    m_ep0_mps = 8U;
    m_txerr_count = 0U;
    return hal::error::k_ok;
}

std::int32_t dwc2_host::enumerate_device(hal::usb_host_device_info* info) noexcept
{
    if (info == nullptr || !m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }

    std::uint8_t dev[18] = {};
    hal::usb_setup_packet setup{};
    setup.bm_request_type = 0x80U;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8U;
    setup.w_length = 8U;
    std::int32_t rc = control_xfer(setup, dev, 8U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_ep0_mps = dev[7] == 0U ? 64U : dev[7];

    setup = {};
    setup.b_request = k_req_set_address;
    setup.w_value = 1U;
    rc = control_xfer(setup, nullptr, 0U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    delay_us(2000U);
    m_addr = 1U;

    setup = {};
    setup.bm_request_type = 0x80U;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8U;
    setup.w_length = 18U;
    rc = control_xfer(setup, dev, 18U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    std::uint8_t cfg_head[9] = {};
    setup.w_value = static_cast<std::uint16_t>(k_desc_config) << 8U;
    setup.w_length = 9U;
    rc = control_xfer(setup, cfg_head, 9U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint16_t total =
        static_cast<std::uint16_t>(cfg_head[2]) |
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(cfg_head[3]) << 8U);
    if (total < 9U || total > 256U)
    {
        return hal::error::k_io;
    }
    std::uint8_t cfg[256] = {};
    setup.w_length = total;
    rc = control_xfer(setup, cfg, total);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    const std::uint8_t configuration = cfg[5] == 0U ? 1U : cfg[5];
    setup = {};
    setup.b_request = k_req_set_configuration;
    setup.w_value = configuration;
    rc = control_xfer(setup, nullptr, 0U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    info->address = m_addr;
    info->configuration = configuration;
    info->ep0_max_packet = m_ep0_mps;
    info->vendor_id =
        static_cast<std::uint16_t>(dev[8] | (static_cast<std::uint16_t>(dev[9]) << 8U));
    info->product_id =
        static_cast<std::uint16_t>(dev[10] | (static_cast<std::uint16_t>(dev[11]) << 8U));
    return hal::error::k_ok;
}

std::int32_t dwc2_host::enumerate_msc(hal::usb_host_msc_info* info) noexcept
{
    if (info == nullptr || !m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }

    std::uint8_t dev[18] = {};
    hal::usb_setup_packet setup{};
    setup.bm_request_type = 0x80U;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8U;
    setup.w_length = 8U;
    std::int32_t rc = control_xfer(setup, dev, 8U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_ep0_mps = dev[7] == 0U ? 64U : dev[7];

    setup = {};
    setup.b_request = k_req_set_address;
    setup.w_value = 1U;
    rc = control_xfer(setup, nullptr, 0U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    delay_us(2000U);
    m_addr = 1U;

    setup = {};
    setup.bm_request_type = 0x80U;
    setup.b_request = k_req_get_descriptor;
    setup.w_value = static_cast<std::uint16_t>(k_desc_device) << 8U;
    setup.w_length = 18U;
    rc = control_xfer(setup, dev, 18U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    std::uint8_t cfg_head[9] = {};
    setup.w_value = static_cast<std::uint16_t>(k_desc_config) << 8U;
    setup.w_length = 9U;
    rc = control_xfer(setup, cfg_head, 9U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint16_t total =
        static_cast<std::uint16_t>(cfg_head[2]) |
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(cfg_head[3]) << 8U);
    if (total < 9U || total > 256U)
    {
        return hal::error::k_io;
    }

    std::uint8_t cfg[256] = {};
    setup.w_length = total;
    rc = control_xfer(setup, cfg, total);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    hal::usb_host_msc_info parsed{};
    parsed.address = m_addr;
    parsed.configuration = cfg[5] == 0U ? 1U : cfg[5];
    parsed.ep0_max_packet = m_ep0_mps;
    if (!parse_msc_descriptors(cfg, total, &parsed))
    {
        return hal::error::k_no_sys;
    }

    setup = {};
    setup.b_request = k_req_set_configuration;
    setup.w_value = parsed.configuration;
    rc = control_xfer(setup, nullptr, 0U);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    m_msc = parsed;
    m_bulk_out_mps = parsed.bulk_out_max_packet == 0U ? 64U : parsed.bulk_out_max_packet;
    m_bulk_in_mps = parsed.bulk_in_max_packet == 0U ? 64U : parsed.bulk_in_max_packet;
    m_bulk_out_toggle = 0U;
    m_bulk_in_toggle = 0U;
    *info = parsed;
    return hal::error::k_ok;
}

std::int32_t dwc2_host::configure_bulk_pipe(bool in, std::uint16_t max_packet) noexcept
{
    if (max_packet == 0U || max_packet > 1024U)
    {
        return hal::error::k_invalid;
    }
    if (in)
    {
        m_bulk_in_mps = max_packet;
        m_bulk_in_toggle = 0U;
    }
    else
    {
        m_bulk_out_mps = max_packet;
        m_bulk_out_toggle = 0U;
    }
    return hal::error::k_ok;
}

std::int32_t dwc2_host::control(const hal::usb_setup_packet& setup, void* data,
                                std::uint16_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    return control_xfer(setup, data, len);
}

std::int32_t dwc2_host::bulk_out(std::uint8_t ep, const void* data, std::uint32_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    const std::uint16_t mps = m_bulk_out_mps == 0U ? 64U : m_bulk_out_mps;
    const std::uint32_t pid = m_bulk_out_toggle != 0U ? k_pid_data1 : k_pid_data0;
    const std::int32_t rc = channel_xfer(
        k_ch_bulk_out, ep, false, 2U, mps, pid,
        const_cast<std::uint8_t*>(static_cast<const std::uint8_t*>(data)), len, 10000U);
    if (rc >= 0)
    {
        const std::uint32_t pkts = (len == 0U) ? 1U : ((len + mps - 1U) / mps);
        if ((pkts & 1U) != 0U)
        {
            m_bulk_out_toggle ^= 1U;
        }
    }
    return rc;
}

std::int32_t dwc2_host::bulk_in(std::uint8_t ep, void* data, std::uint32_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    const std::uint16_t mps = m_bulk_in_mps == 0U ? 64U : m_bulk_in_mps;
    const std::uint32_t pid = m_bulk_in_toggle != 0U ? k_pid_data1 : k_pid_data0;
    const std::int32_t rc = channel_xfer(k_ch_bulk_in, ep, true, 2U, mps, pid,
                                         static_cast<std::uint8_t*>(data), len, 10000U);
    if (rc >= 0)
    {
        const std::uint32_t got = static_cast<std::uint32_t>(rc);
        const std::uint32_t pkts = (got == 0U) ? 1U : ((got + mps - 1U) / mps);
        if ((pkts & 1U) != 0U)
        {
            m_bulk_in_toggle ^= 1U;
        }
    }
    return rc;
}

std::uint32_t dwc2_host::debug_hprt() const noexcept
{
    return m_ready ? read_host(k_hprt) : 0U;
}

std::uint32_t dwc2_host::debug_hcint(std::uint8_t ch) const noexcept
{
    if (ch == 0U)
    {
        return m_last_hcint;
    }
    if (ch == 1U)
    {
        return m_last_hcchar;
    }
    if (ch == 2U)
    {
        return m_last_hctsiz;
    }
    if (ch == 3U)
    {
        return m_last_hnptx;
    }
    if (!m_ready || ch > 7U)
    {
        return 0U;
    }
    return read_ch(ch, k_hcint);
}

std::uint32_t dwc2_host::debug_hfnum() const noexcept
{
    return m_ready ? read_host(k_hfnum) : 0U;
}

} // namespace drivers
} // namespace hephaestus
