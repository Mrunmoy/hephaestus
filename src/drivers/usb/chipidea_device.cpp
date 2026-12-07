// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_chipidea.hpp"

#include <cstdint>
#include <cstring>

namespace hephaestus
{
namespace drivers
{
namespace
{

namespace usb = hal::usb;

constexpr std::uint32_t k_cmd = 0x140U;
constexpr std::uint32_t k_sts = 0x144U;
constexpr std::uint32_t k_intr = 0x148U;
constexpr std::uint32_t k_device_addr = 0x154U;
constexpr std::uint32_t k_endpt_list_addr = 0x158U;
constexpr std::uint32_t k_ulpi_view = 0x170U;
constexpr std::uint32_t k_port_sc = 0x184U;
constexpr std::uint32_t k_otg_sc = 0x1A4U;
constexpr std::uint32_t k_mode = 0x1A8U;
constexpr std::uint32_t k_endpt_setup_stat = 0x1ACU;
constexpr std::uint32_t k_endpt_prime = 0x1B0U;
constexpr std::uint32_t k_endpt_flush = 0x1B4U;
constexpr std::uint32_t k_endpt_stat = 0x1B8U;
constexpr std::uint32_t k_endpt_complete = 0x1BCU;
constexpr std::uint32_t k_endpt_ctrl0 = 0x1C0U;

constexpr std::uint32_t k_cmd_rs = 1U << 0U;
constexpr std::uint32_t k_cmd_rst = 1U << 1U;
constexpr std::uint32_t k_cmd_sutw = 1U << 13U;

constexpr std::uint32_t k_sts_ui = 1U << 0U;
constexpr std::uint32_t k_sts_uei = 1U << 1U;
constexpr std::uint32_t k_sts_pci = 1U << 2U;
constexpr std::uint32_t k_sts_sei = 1U << 4U;
constexpr std::uint32_t k_sts_uri = 1U << 6U;
constexpr std::uint32_t k_sts_sri = 1U << 7U;
constexpr std::uint32_t k_sts_sli = 1U << 8U;

constexpr std::uint32_t k_mode_cm_mask = 0x3U;
constexpr std::uint32_t k_mode_cm_device = 0x2U;
constexpr std::uint32_t k_mode_slom = 1U << 3U;

constexpr std::uint32_t k_port_susp = 1U << 7U;
constexpr std::uint32_t k_port_pr = 1U << 8U;

constexpr std::uint32_t k_dev_addr_shift = 25U;
constexpr std::uint32_t k_dev_addr_usb_adra = 1U << 24U;

constexpr std::uint32_t k_ulpi_rw = 1U << 29U;
constexpr std::uint32_t k_ulpi_run = 1U << 30U;
constexpr std::uint32_t k_ulpi_wake = 1U << 31U;

constexpr std::uint32_t k_ctrl_rx_stall = 1U << 0U;
constexpr std::uint32_t k_ctrl_rx_type_shift = 2U;
constexpr std::uint32_t k_ctrl_rx_toggle_reset = 1U << 6U;
constexpr std::uint32_t k_ctrl_rx_enable = 1U << 7U;
constexpr std::uint32_t k_ctrl_tx_stall = 1U << 16U;
constexpr std::uint32_t k_ctrl_tx_type_shift = 18U;
constexpr std::uint32_t k_ctrl_tx_toggle_reset = 1U << 22U;
constexpr std::uint32_t k_ctrl_tx_enable = 1U << 23U;
constexpr std::uint32_t k_ep_type_control = 0U;
constexpr std::uint32_t k_ep_type_bulk = 2U;

constexpr std::uint32_t k_qh_cap_mpl_shift = 16U;
constexpr std::uint32_t k_qh_cap_ios = 1U << 15U;
constexpr std::uint32_t k_dtd_terminate = 1U;
constexpr std::uint32_t k_dtd_active = 1U << 7U;
constexpr std::uint32_t k_dtd_halted = 1U << 6U;
constexpr std::uint32_t k_dtd_buf_err = 1U << 5U;
constexpr std::uint32_t k_dtd_xact_err = 1U << 3U;
constexpr std::uint32_t k_dtd_ioc = 1U << 15U;
constexpr std::uint32_t k_dtd_err_mask = k_dtd_halted | k_dtd_buf_err | k_dtd_xact_err;
constexpr std::uint32_t k_dtd_len_shift = 16U;
constexpr std::uint32_t k_dtd_len_mask = 0x7FFFU;

constexpr std::uint32_t k_event_reset = 1U << 0U;
constexpr std::uint32_t k_event_enumerated = 1U << 1U;
constexpr std::uint32_t k_event_suspend = 1U << 2U;
constexpr std::uint32_t k_event_resume = 1U << 3U;
constexpr std::uint32_t k_event_sof = 1U << 4U;

constexpr std::uint8_t k_req_type_mask = 0x60U;
constexpr std::uint8_t k_req_type_standard = 0x00U;
constexpr std::uint8_t k_recipient_mask = 0x1FU;
constexpr std::uint8_t k_recipient_device = 0x00U;
constexpr std::uint8_t k_recipient_interface = 0x01U;
constexpr std::uint8_t k_recipient_endpoint = 0x02U;
constexpr std::uint16_t k_feature_endpoint_halt = 0U;

std::uint32_t ep_mask(std::uint8_t ep, bool in) noexcept
{
    return in ? (1U << (16U + ep)) : (1U << ep);
}

std::uint32_t qh_index(std::uint8_t ep, bool in) noexcept
{
    return static_cast<std::uint32_t>(ep) * 2U + (in ? 1U : 0U);
}

hal::setup_packet parse_setup(const std::uint8_t raw[8]) noexcept
{
    hal::setup_packet sp{};
    sp.bm_request_type = raw[0];
    sp.b_request = raw[1];
    sp.w_value = static_cast<std::uint16_t>(raw[2]) |
                 static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[3]) << 8U);
    sp.w_index = static_cast<std::uint16_t>(raw[4]) |
                 static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[5]) << 8U);
    sp.w_length = static_cast<std::uint16_t>(raw[6]) |
                  static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[7]) << 8U);
    return sp;
}

bool setup_shape_valid(const hal::setup_packet& setup) noexcept
{
    const bool dir_in = (setup.bm_request_type & 0x80U) != 0U;
    const std::uint8_t rec = setup.bm_request_type & k_recipient_mask;
    switch (setup.b_request)
    {
        case usb::k_req_get_status:
            return dir_in &&
                   (rec == k_recipient_device || rec == k_recipient_interface ||
                    rec == k_recipient_endpoint) &&
                   setup.w_length == 2U;
        case usb::k_req_clear_feature:
        case usb::k_req_set_feature:
            return !dir_in &&
                   (rec == k_recipient_device || rec == k_recipient_interface ||
                    rec == k_recipient_endpoint) &&
                   setup.w_length == 0U;
        case usb::k_req_set_address:
            return !dir_in && rec == k_recipient_device && setup.w_index == 0U &&
                   setup.w_length == 0U;
        case usb::k_req_get_descriptor: return dir_in && rec == k_recipient_device;
        case usb::k_req_get_configuration:
            return dir_in && rec == k_recipient_device && setup.w_value == 0U &&
                   setup.w_index == 0U && setup.w_length == 1U;
        case usb::k_req_set_configuration:
            return !dir_in && rec == k_recipient_device && setup.w_index == 0U &&
                   setup.w_length == 0U;
        case usb::k_req_get_interface:
            return dir_in && rec == k_recipient_interface && setup.w_value == 0U &&
                   setup.w_length == 1U;
        case usb::k_req_set_interface:
            return !dir_in && rec == k_recipient_interface && setup.w_length == 0U;
        default: return false;
    }
}

} // namespace

std::uint32_t chipidea_device::read_usb(std::uint32_t off) const noexcept
{
    return (m_env.bus != nullptr) ? m_env.bus->read32(m_cfg.usb_base, off) : 0U;
}

void chipidea_device::write_usb(std::uint32_t off, std::uint32_t val) const noexcept
{
    if (m_env.bus != nullptr)
    {
        m_env.bus->write32(m_cfg.usb_base, off, val);
    }
}

bool chipidea_device::wait_usb_clear(std::uint32_t off, std::uint32_t mask,
                                     std::uint32_t timeout_ms) const noexcept
{
    const std::uint64_t t0 = m_env.clock != nullptr ? m_env.clock->now_us() : 0U;
    const std::uint64_t budget = static_cast<std::uint64_t>(timeout_ms) * 1000U;
    std::uint64_t spins = static_cast<std::uint64_t>(timeout_ms) * 20000ULL + 1ULL;
    if (spins > 2000000ULL)
    {
        spins = 2000000ULL;
    }
    while (spins != 0U)
    {
        if ((read_usb(off) & mask) == 0U)
        {
            return true;
        }
        if (m_env.clock != nullptr && t0 != 0U && (m_env.clock->now_us() - t0) > budget)
        {
            return false;
        }
        --spins;
    }
    return false;
}

void chipidea_device::release_phy_clock() const noexcept
{
    if (!m_cfg.is_usb0)
    {
        return;
    }
    // UG585 App. B.34 PORTSC1: clear W1C bits (CSC=1, PEC=3, OCC=5), PR=8, PHCD=23,
    // PTS2=25, PTS[0]=30 without forcing PFSC (bit 24); ensure PTS[1]=1 (ULPI).
    std::uint32_t port = read_usb(k_port_sc);
    port &= ~((1U << 1U) | (1U << 3U) | (1U << 5U) | (1U << 8U) | (1U << 23U) | (1U << 24U) |
              (1U << 25U) | (1U << 30U));
    port |= (1U << 31U);
    write_usb(k_port_sc, port);
}

bool chipidea_device::ulpi_idle() noexcept
{
    release_phy_clock();
    if (wait_usb_clear(k_ulpi_view, k_ulpi_run, 20U) &&
        wait_usb_clear(k_ulpi_view, k_ulpi_wake, 20U))
    {
        return true;
    }
    if (m_env.bus != nullptr && m_env.clock != nullptr)
    {
        m_hooks.pulse_usb_reset(*m_env.bus, m_cfg, *m_env.clock);
    }
    write_usb(k_mode, k_mode_cm_device | k_mode_slom);
    release_phy_clock();
    return wait_usb_clear(k_ulpi_view, k_ulpi_run, 20U) &&
           wait_usb_clear(k_ulpi_view, k_ulpi_wake, 20U);
}

bool chipidea_device::ulpi_write(std::uint8_t addr, std::uint8_t value) noexcept
{
    if (!ulpi_idle())
    {
        return false;
    }
    write_usb(k_ulpi_view, k_ulpi_wake);
    if (!wait_usb_clear(k_ulpi_view, k_ulpi_wake, 20U))
    {
        return false;
    }
    write_usb(k_ulpi_view, (static_cast<std::uint32_t>(addr) << 16U) | k_ulpi_rw | k_ulpi_run |
                               static_cast<std::uint32_t>(value));
    if (wait_usb_clear(k_ulpi_view, k_ulpi_run, 20U))
    {
        return true;
    }
    if (m_env.bus != nullptr && m_env.clock != nullptr)
    {
        m_hooks.pulse_usb_reset(*m_env.bus, m_cfg, *m_env.clock);
    }
    write_usb(k_mode, k_mode_cm_device | k_mode_slom);
    return false;
}

bool chipidea_device::ulpi_read(std::uint8_t addr, std::uint8_t* value) noexcept
{
    if (value == nullptr || !ulpi_idle())
    {
        return false;
    }
    write_usb(k_ulpi_view, k_ulpi_wake);
    if (!wait_usb_clear(k_ulpi_view, k_ulpi_wake, 20U))
    {
        return false;
    }
    write_usb(k_ulpi_view, (static_cast<std::uint32_t>(addr) << 16U) | k_ulpi_run);
    if (!wait_usb_clear(k_ulpi_view, k_ulpi_run, 20U))
    {
        return false;
    }
    *value = static_cast<std::uint8_t>((read_usb(k_ulpi_view) >> 8U) & 0xFFU);
    return true;
}

void chipidea_device::configure_phy_for_device() noexcept
{
    if (m_cfg.is_usb0)
    {
        bool awake = false;
        for (std::uint32_t attempt = 0U; attempt < 8U && !awake; ++attempt)
        {
            std::uint8_t id0 = 0U;
            if (ulpi_read(0x00U, &id0) && id0 == 0x51U)
            {
                awake = true;
                break;
            }
            if (m_env.bus != nullptr && m_env.clock != nullptr)
            {
                m_hooks.pulse_usb_reset(*m_env.bus, m_cfg, *m_env.clock);
            }
        }
        if (!awake)
        {
            write_usb(k_mode, k_mode_cm_device | k_mode_slom);
            return;
        }
        for (std::uint32_t attempt = 0U; attempt < 4U; ++attempt)
        {
            if (!ulpi_write(0x06U, 0x1FU) || !ulpi_write(0x05U, 1U << 6U))
            {
                continue;
            }
            std::uint8_t fn = 0xFFU;
            if (ulpi_read(0x04U, &fn) && fn == 0x40U)
            {
                break;
            }
        }
        [[maybe_unused]] const bool otg_ok =
            ulpi_write(0x0CU, 0xFEU) && ulpi_write(0x0BU, 0x01U) && ulpi_write(0x0BU, 0x06U);
        write_usb(k_mode, k_mode_cm_device | k_mode_slom);
        return;
    }
    [[maybe_unused]] const bool ok = ulpi_write(0x0CU, 0x7EU) && ulpi_write(0x05U, 1U << 6U);
}

std::int32_t chipidea_device::controller_reset() const noexcept
{
    write_usb(k_cmd, read_usb(k_cmd) & ~k_cmd_rs);
    write_usb(k_cmd, read_usb(k_cmd) | k_cmd_rst);
    if (!wait_usb_clear(k_cmd, k_cmd_rst, 100U))
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

void chipidea_device::core_reset_queues() noexcept
{
    std::memset(m_arena.qh_table, 0, sizeof(chipidea_dqh) * k_qh_count);
    std::memset(m_arena.dtds, 0, sizeof(chipidea_dtd) * k_qh_count);
    std::memset(m_arena.ep_bufs, 0,
                static_cast<std::size_t>(k_qh_count) * chipidea_device_arena::k_max_packet);
    for (std::uint32_t i = 0U; i < k_qh_count; ++i)
    {
        m_pending[i] = false;
        m_req_len[i] = 0U;
        m_arena.qh_table[i].next_dtd = k_dtd_terminate;
        m_arena.qh_table[i].cap = static_cast<std::uint32_t>(chipidea_device_arena::k_max_packet)
                                  << k_qh_cap_mpl_shift;
    }
    m_arena.qh_table[qh_index(0U, false)].cap |= k_qh_cap_ios;

    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.qh_table),
                                      sizeof(chipidea_dqh) * k_qh_count);
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.dtds),
                                      sizeof(chipidea_dtd) * k_qh_count);
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.ep_bufs),
                                      static_cast<std::size_t>(k_qh_count) *
                                          chipidea_device_arena::k_max_packet);
    }
    write_usb(k_endpt_list_addr,
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.qh_table[0])));
}

void chipidea_device::xfer_cancel(std::uint8_t ep, bool in) noexcept
{
    if (ep >= chipidea_device_arena::k_ep_count)
    {
        return;
    }
    const std::uint32_t idx = qh_index(ep, in);
    const std::uint32_t mask = ep_mask(ep, in);
    if (!m_pending[idx] && (read_usb(k_endpt_stat) & mask) == 0U)
    {
        return;
    }
    for (std::uint32_t attempt = 0U; attempt < 4U; ++attempt)
    {
        write_usb(k_endpt_flush, mask);
        [[maybe_unused]] const bool flushed = wait_usb_clear(k_endpt_flush, mask, 2U);
        if ((read_usb(k_endpt_stat) & mask) == 0U)
        {
            break;
        }
    }
    if ((read_usb(k_endpt_stat) & mask) != 0U)
    {
        return;
    }
    write_usb(k_endpt_complete, mask);
    if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(
            reinterpret_cast<std::uintptr_t>(&m_arena.qh_table[idx]), 32U);
    }
    m_arena.qh_table[idx].next_dtd = k_dtd_terminate;
    m_arena.qh_table[idx].token = 0U;
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(&m_arena.qh_table[idx]),
                                      32U);
    }
    m_pending[idx] = false;
}

void chipidea_device::core_flush_all() noexcept
{
    for (std::uint8_t ep = 0U; ep < chipidea_device_arena::k_ep_count; ++ep)
    {
        xfer_cancel(ep, false);
        xfer_cancel(ep, true);
    }
    write_usb(k_endpt_setup_stat, read_usb(k_endpt_setup_stat));
    write_usb(k_endpt_complete, 0xFFFFFFFFU);
}

std::int32_t chipidea_device::xfer_start(std::uint8_t ep, bool in, const std::uint8_t* data,
                                         std::uint16_t len) noexcept
{
    if (ep >= chipidea_device_arena::k_ep_count || len > chipidea_device_arena::k_max_packet)
    {
        return hal::error::k_invalid;
    }
    if (in && len > 0U && data == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t idx = qh_index(ep, in);
    if (m_pending[idx])
    {
        return hal::error::k_busy;
    }

    std::uint8_t* buf = m_arena.ep_bufs[idx];
    if (in)
    {
        if (len > 0U)
        {
            std::memcpy(buf, data, len);
        }
        if (m_env.cache != nullptr)
        {
            m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(buf),
                                          chipidea_device_arena::k_max_packet);
        }
    }
    else if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(buf),
                                            chipidea_device_arena::k_max_packet);
    }

    chipidea_dtd& td = m_arena.dtds[idx];
    const std::uintptr_t pa = reinterpret_cast<std::uintptr_t>(buf);
    td.next = k_dtd_terminate;
    td.token = (static_cast<std::uint32_t>(len) << k_dtd_len_shift) | k_dtd_ioc | k_dtd_active;
    td.buffer[0] = static_cast<std::uint32_t>(pa);
    for (std::uint32_t i = 1U; i < 5U; ++i)
    {
        td.buffer[i] = static_cast<std::uint32_t>((pa & ~std::uintptr_t{0xFFFU}) +
                                                  (static_cast<std::uintptr_t>(i) * 0x1000U));
    }
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(&td), sizeof(td));
        m_env.cache->invalidate_from_device(
            reinterpret_cast<std::uintptr_t>(&m_arena.qh_table[idx]), 32U);
    }

    m_arena.qh_table[idx].next_dtd =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&td));
    m_arena.qh_table[idx].token = 0U;
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(&m_arena.qh_table[idx]),
                                      32U);
    }

    m_pending[idx] = true;
    m_req_len[idx] = len;
    const std::uint32_t mask = ep_mask(ep, in);
    write_usb(k_endpt_prime, mask);
    [[maybe_unused]] const bool primed = wait_usb_clear(k_endpt_prime, mask, 2U);
    return hal::error::k_ok;
}

chipidea_device::xfer_state chipidea_device::xfer_poll(std::uint8_t ep, bool in,
                                                       std::uint16_t* actual) noexcept
{
    if (ep >= chipidea_device_arena::k_ep_count)
    {
        return xfer_state::idle;
    }
    const std::uint32_t idx = qh_index(ep, in);
    if (!m_pending[idx])
    {
        return xfer_state::idle;
    }

    chipidea_dtd& td = m_arena.dtds[idx];
    if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(&td), sizeof(td));
        m_env.cache->data_memory_barrier();
    }
    const std::uint32_t token = td.token;
    if ((token & k_dtd_active) != 0U && (token & k_dtd_err_mask) == 0U)
    {
        return xfer_state::active;
    }

    const std::uint32_t mask = ep_mask(ep, in);
    write_usb(k_endpt_complete, mask);
    m_pending[idx] = false;

    if ((token & k_dtd_err_mask) != 0U)
    {
        xfer_cancel(ep, in);
        return xfer_state::error;
    }

    if (actual != nullptr)
    {
        const std::uint32_t remaining = (token >> k_dtd_len_shift) & k_dtd_len_mask;
        *actual = static_cast<std::uint16_t>(
            m_req_len[idx] > remaining ? (m_req_len[idx] - remaining) : 0U);
    }
    if (!in && m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(m_arena.ep_bufs[idx]),
                                            chipidea_device_arena::k_max_packet);
    }
    return xfer_state::done;
}

bool chipidea_device::xfer_pending(std::uint8_t ep, bool in) const noexcept
{
    return ep < chipidea_device_arena::k_ep_count && m_pending[qh_index(ep, in)];
}

bool chipidea_device::read_setup_packet(std::uint8_t out[8]) noexcept
{
    if ((read_usb(k_endpt_setup_stat) & 1U) == 0U)
    {
        return false;
    }
    const chipidea_dqh& qh0 = m_arena.qh_table[qh_index(0U, false)];
    std::uint32_t words[2] = {};
    std::uint32_t guard = 0U;
    do
    {
        write_usb(k_cmd, read_usb(k_cmd) | k_cmd_sutw);
        if (m_env.cache != nullptr)
        {
            m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(&qh0),
                                                sizeof(qh0));
            m_env.cache->data_memory_barrier();
        }
        words[0] = qh0.setup[0];
        words[1] = qh0.setup[1];
        ++guard;
    } while ((read_usb(k_cmd) & k_cmd_sutw) == 0U && guard < 16U);

    write_usb(k_endpt_setup_stat, 1U);
    write_usb(k_cmd, read_usb(k_cmd) & ~k_cmd_sutw);
    std::memcpy(out, words, 8U);
    std::memcpy(m_last_setup, words, 8U);
    ++m_setup_count;
    return true;
}

void chipidea_device::select_controller(std::uint32_t index) noexcept
{
    m_cfg = (index == 0U) ? k_zynq7000_usb0_cfg : k_zynq7000_usb1_cfg;
}

std::uint32_t chipidea_device::phy_id() noexcept
{
    std::uint8_t id[4] = {};
    for (std::uint8_t i = 0U; i < 4U; ++i)
    {
        if (!ulpi_read(i, &id[i]))
        {
            return 0xFFFFFFFFU;
        }
    }
    return (static_cast<std::uint32_t>(id[0]) << 24U) | (static_cast<std::uint32_t>(id[1]) << 16U) |
           (static_cast<std::uint32_t>(id[2]) << 8U) | id[3];
}

std::uint32_t chipidea_device::otg_status() const noexcept
{
    return read_usb(k_otg_sc);
}

void chipidea_device::arm_id_pullup() noexcept
{
    if (!m_cfg.is_usb0)
    {
        return;
    }
    release_phy_clock();
    [[maybe_unused]] const bool ok = ulpi_write(0x0BU, 0x01U);
}

std::uint8_t chipidea_device::phy_reg(std::uint8_t addr) noexcept
{
    std::uint8_t value = 0xFFU;
    if (!ulpi_read(addr, &value))
    {
        return 0xFFU;
    }
    return value;
}

std::uint32_t chipidea_device::last_setup(std::uint8_t out[8]) const noexcept
{
    if (out != nullptr)
    {
        std::memcpy(out, m_last_setup, 8U);
    }
    return m_setup_count;
}

void chipidea_device::handle_bus_reset() noexcept
{
    m_enumerated = false;
    m_suspended = false;
    write_usb(k_endpt_setup_stat, read_usb(k_endpt_setup_stat));
    write_usb(k_endpt_complete, 0xFFFFFFFFU);
    write_usb(k_device_addr, 0U);
    core_flush_all();
    [[maybe_unused]] const std::int32_t bulk_ign = bulk_deinit(1U);
    ep0_reset();
    [[maybe_unused]] const std::int32_t ep0_ign = ep0_init();
}

std::uint32_t chipidea_device::take_pending_event() noexcept
{
    static constexpr std::uint32_t k_order[] = {k_event_reset, k_event_enumerated, k_event_suspend,
                                                k_event_resume, k_event_sof};
    for (const std::uint32_t bit : k_order)
    {
        if ((m_pending_events & bit) != 0U)
        {
            m_pending_events &= ~bit;
            return bit;
        }
    }
    return 0U;
}

void chipidea_device::latch_hardware_events() noexcept
{
    const std::uint32_t sts = read_usb(k_sts);
    if (sts == 0U)
    {
        return;
    }
    write_usb(k_sts, sts & (k_sts_ui | k_sts_uei | k_sts_sei));
    if ((sts & k_sts_uri) != 0U)
    {
        write_usb(k_sts, k_sts_uri);
        handle_bus_reset();
        m_pending_events |= k_event_reset;
        m_resetting = true;
    }
    if (m_resetting && (read_usb(k_port_sc) & k_port_pr) == 0U)
    {
        m_resetting = false;
        m_enumerated = true;
        m_pending_events |= k_event_enumerated;
    }
    if ((sts & k_sts_sli) != 0U)
    {
        write_usb(k_sts, k_sts_sli);
        m_suspended = true;
        m_pending_events |= k_event_suspend;
    }
    if ((sts & k_sts_pci) != 0U)
    {
        write_usb(k_sts, k_sts_pci);
        if (m_suspended && (read_usb(k_port_sc) & k_port_susp) == 0U)
        {
            m_suspended = false;
            m_pending_events |= k_event_resume;
        }
    }
    if ((sts & k_sts_sri) != 0U)
    {
        write_usb(k_sts, k_sts_sri);
        if (m_sof_enabled)
        {
            m_pending_events |= k_event_sof;
        }
    }
}

void chipidea_device::arm_usb_irq() noexcept
{
    m_irq_armed = true;
    std::uint32_t intr = k_sts_ui | k_sts_uei | k_sts_pci | k_sts_uri | k_sts_sli;
    if (m_sof_enabled)
    {
        intr |= k_sts_sri;
    }
    write_usb(k_intr, intr);
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->enable_line(m_cfg.gic_irq, 0xA0U);
    }
}

std::int32_t chipidea_device::init(const hal::usb_device_config& config) noexcept
{
    if (config.rx_fifo_words == 0U || config.ep0_tx_fifo_words == 0U || m_env.bus == nullptr ||
        m_arena.qh_table == nullptr || m_arena.dtds == nullptr || m_arena.ep_bufs == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_initialized = false;
    m_started = false;
    m_enumerated = false;
    m_resetting = false;
    m_suspended = false;
    m_pending_events = 0U;
    m_sof_enabled = config.sof_interrupt;

    m_hooks.enable_controller_clock(*m_env.bus, m_cfg);

    const std::int32_t st = controller_reset();
    if (st != hal::error::k_ok)
    {
        return st;
    }

    write_usb(k_mode, k_mode_cm_device | k_mode_slom);
    if ((read_usb(k_mode) & k_mode_cm_mask) != k_mode_cm_device)
    {
        return hal::error::k_io;
    }

    configure_phy_for_device();
    core_reset_queues();

    write_usb(k_device_addr, 0U);
    write_usb(k_sts, 0xFFFFFFFFU);
    std::uint32_t intr = k_sts_ui | k_sts_uei | k_sts_pci | k_sts_sei | k_sts_uri | k_sts_sli;
    if (config.sof_interrupt)
    {
        intr |= k_sts_sri;
    }
    write_usb(k_intr, intr);

    const std::int32_t ep0 = ep0_init();
    if (ep0 != hal::error::k_ok)
    {
        return ep0;
    }
    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::start() noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t ep0 = ep0_init();
    if (ep0 != hal::error::k_ok)
    {
        return ep0;
    }
    if (m_cfg.is_usb0)
    {
        if (!hal::usb_device_plug_is_peripheral(read_usb(k_otg_sc)))
        {
            return hal::error::k_again;
        }
        release_phy_clock();
        std::uint8_t fn = 0U;
        std::uint8_t otg = 0U;
        bool idle = false;
        for (std::uint32_t attempt = 0U; attempt < 4U && !idle; ++attempt)
        {
            if (!ulpi_write(0x05U, 0x10U) || !ulpi_write(0x06U, 0x1FU) ||
                !ulpi_write(0x05U, 1U << 6U))
            {
                continue;
            }
            idle = ulpi_read(0x04U, &fn) && (fn & 0x04U) == 0U;
        }
        if (!idle)
        {
            return hal::error::k_again;
        }
        if (!ulpi_write(0x0CU, 0xFEU) || !ulpi_write(0x0BU, 0x01U) || !ulpi_write(0x0BU, 0x06U))
        {
            return hal::error::k_again;
        }
        if (!ulpi_read(0x0AU, &otg) || (otg & 0x06U) != 0x06U)
        {
            return hal::error::k_again;
        }
        if (!ulpi_write(0x0CU, 0x06U) || !ulpi_read(0x0AU, &otg) || (otg & 0x06U) != 0U)
        {
            [[maybe_unused]] const bool restore = ulpi_write(0x0BU, 0x06U);
            return hal::error::k_again;
        }
        if (!ulpi_write(0x05U, 0x05U))
        {
            [[maybe_unused]] const bool restore =
                ulpi_write(0x06U, 0x07U) && ulpi_write(0x0BU, 0x06U);
            return hal::error::k_again;
        }
        write_usb(k_mode, k_mode_cm_device | k_mode_slom);
        core_reset_queues();
        const std::int32_t ep0_after_reset = ep0_init();
        if (ep0_after_reset != hal::error::k_ok)
        {
            return ep0_after_reset;
        }
        write_usb(k_device_addr, 0U);
        write_usb(k_intr, k_sts_ui | k_sts_uei | k_sts_pci | k_sts_sei | k_sts_uri | k_sts_sli);
        write_usb(k_cmd, read_usb(k_cmd) | k_cmd_rs);
        std::uint32_t otgsc = read_usb(k_otg_sc);
        otgsc &= ~((1U << 16U) | (1U << 17U) | (1U << 18U) | (1U << 19U) | (1U << 20U) |
                   (1U << 21U) | (1U << 22U));
        otgsc |= (1U << 3U);
        write_usb(k_otg_sc, otgsc);
        arm_usb_irq();
        m_started = true;
        return hal::error::k_ok;
    }

    write_usb(k_cmd, read_usb(k_cmd) | k_cmd_rs);
    arm_usb_irq();
    m_started = true;
    return hal::error::k_ok;
}

void chipidea_device::stop() noexcept
{
    if (!m_initialized)
    {
        return;
    }
    m_irq_armed = false;
    write_usb(k_intr, 0U);
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->disable_line(m_cfg.gic_irq);
    }
    write_usb(k_cmd, read_usb(k_cmd) & ~k_cmd_rs);
    if (m_cfg.is_usb0)
    {
        [[maybe_unused]] const bool ok = ulpi_write(0x06U, 0x07U) && ulpi_write(0x0BU, 0x06U);
    }
    [[maybe_unused]] const std::int32_t bulk_ign = bulk_deinit(1U);
    core_flush_all();
    m_started = false;
    m_enumerated = false;
    m_resetting = false;
    m_suspended = false;
    m_pending_events = 0U;
}

std::int32_t chipidea_device::poll_event(hal::usb_device_event* out_event) noexcept
{
    if (out_event == nullptr)
    {
        return hal::error::k_invalid;
    }
    *out_event = hal::usb_device_event::none;
    if (!m_initialized || !m_started)
    {
        return hal::error::k_invalid;
    }

    latch_hardware_events();
    if ((m_pending_events & (k_event_reset | k_event_enumerated)) == 0U)
    {
        const std::int32_t rx = process_rx_fifo();
        if (rx != hal::error::k_ok && rx != hal::error::k_no_data)
        {
            return rx;
        }
    }

    switch (take_pending_event())
    {
        case k_event_reset: *out_event = hal::usb_device_event::reset; break;
        case k_event_enumerated: *out_event = hal::usb_device_event::enumerated; break;
        case k_event_suspend: *out_event = hal::usb_device_event::suspend; break;
        case k_event_resume: *out_event = hal::usb_device_event::resume; break;
        case k_event_sof: *out_event = hal::usb_device_event::sof; break;
        default: return hal::error::k_no_data;
    }
    return hal::error::k_ok;
}

std::int32_t chipidea_device::process_rx_fifo() noexcept
{
    if (!m_initialized || !m_started)
    {
        return hal::error::k_invalid;
    }
    bool did_work = false;
    if (ep0_poll_in_complete() == hal::error::k_ok)
    {
        did_work = true;
    }
    std::uint8_t raw[8] = {};
    if (read_setup_packet(raw))
    {
        did_work = true;
        [[maybe_unused]] const std::int32_t ign = ep0_handle_setup(parse_setup(raw));
    }
    const std::uint8_t rx_before = m_rx_count;
    bulk_handle_in_interrupt();
    if (m_rx_count > rx_before)
    {
        did_work = true;
    }
    return did_work ? hal::error::k_ok : hal::error::k_no_data;
}

std::int32_t chipidea_device::bulk_receive_ep1(std::uint8_t* buf, std::uint16_t max_len) noexcept
{
    std::uint16_t out_len = 0U;
    const std::int32_t status = bulk_receive(1U, buf, max_len, &out_len);
    return (status != hal::error::k_ok) ? status : static_cast<std::int32_t>(out_len);
}

std::int32_t chipidea_device::bulk_transmit_ep1(const std::uint8_t* buf, std::uint16_t len) noexcept
{
    const std::int32_t status = bulk_send(1U, buf, len);
    return (status != hal::error::k_ok) ? status : static_cast<std::int32_t>(len);
}

bool chipidea_device::handle_irq(std::uint32_t gic_id) noexcept
{
    if (gic_id != m_cfg.gic_irq || !m_irq_armed || !m_started || read_usb(k_sts) == 0U)
    {
        return false;
    }
    latch_hardware_events();
    return true;
}

// ── EP0 Engine ──────────────────────────────────────────────────────────────

std::int32_t chipidea_device::ep0_arm_status_out() noexcept
{
    const std::int32_t st = xfer_start(0U, false, nullptr, chipidea_device_arena::k_max_packet);
    if (st != hal::error::k_ok)
    {
        return st;
    }
    m_ep0_state = ep0_state::status_out;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::ep0_init() noexcept
{
    write_usb(k_endpt_ctrl0, k_ctrl_rx_enable | k_ctrl_tx_enable | k_ctrl_rx_toggle_reset |
                                 k_ctrl_tx_toggle_reset |
                                 (k_ep_type_control << k_ctrl_rx_type_shift) |
                                 (k_ep_type_control << k_ctrl_tx_type_shift));
    m_ep0_state = ep0_state::idle;
    m_ep0_stalled = false;
    m_ep0_config_value = 0U;
    m_ep0_deferred_address = 0U;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::ep0_handle_get_descriptor(const hal::setup_packet& setup) noexcept
{
    const std::uint8_t desc_type = static_cast<std::uint8_t>(setup.w_value >> 8U);
    const std::uint8_t desc_index = static_cast<std::uint8_t>(setup.w_value & 0xFFU);
    const std::uint8_t* src = nullptr;
    std::uint16_t len = 0U;

    switch (desc_type)
    {
        case usb::k_desc_type_device:
            src = m_ep0_bootloader_mode ? usb::k_bootloader_device_descriptor
                                        : usb::k_device_descriptor;
            len = m_ep0_bootloader_mode ? usb::k_bootloader_device_descriptor_len
                                        : usb::k_device_descriptor_len;
            break;
        case usb::k_desc_type_config:
            src = usb::k_config_descriptor;
            len = usb::k_config_descriptor_len;
            break;
        case usb::k_desc_type_string:
        {
            const auto* table = m_ep0_bootloader_mode ? usb::k_bootloader_string_descriptors
                                                      : usb::k_string_descriptors;
            const std::uint8_t count = m_ep0_bootloader_mode ? usb::k_bootloader_string_desc_count
                                                             : usb::k_string_desc_count;
            if (desc_index >= count)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            src = table[desc_index].data;
            len = table[desc_index].length;
            break;
        }
        default: ep0_stall(); return hal::error::k_invalid;
    }

    const std::uint16_t to_send = setup.w_length < len ? setup.w_length : len;
    if (to_send == 0U)
    {
        return ep0_send_zlp();
    }
    return ep0_send_data(src, to_send);
}

std::int32_t chipidea_device::ep0_handle_feature(const hal::setup_packet& setup,
                                                 bool set_feature) noexcept
{
    if ((setup.bm_request_type & k_recipient_mask) != k_recipient_endpoint ||
        setup.w_value != k_feature_endpoint_halt || (setup.w_index & 0x7FU) != 1U ||
        (setup.w_index & 0xFF70U) != 0U)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }
    const bool in_ep = (setup.w_index & 0x80U) != 0U;
    if (set_feature)
    {
        bulk_set_halt(1U, in_ep, true);
    }
    else
    {
        const std::int32_t st = bulk_clear_halt(1U, in_ep);
        if (st != hal::error::k_ok)
        {
            ep0_stall();
            return st;
        }
    }
    return ep0_send_zlp();
}

std::int32_t chipidea_device::ep0_handle_setup(const hal::setup_packet& setup) noexcept
{
    xfer_cancel(0U, true);
    xfer_cancel(0U, false);
    if (m_ep0_stalled)
    {
        write_usb(k_endpt_ctrl0, read_usb(k_endpt_ctrl0) & ~(k_ctrl_rx_stall | k_ctrl_tx_stall));
        m_ep0_stalled = false;
    }
    m_ep0_state = ep0_state::idle;

    if ((setup.bm_request_type & k_req_type_mask) != k_req_type_standard ||
        !setup_shape_valid(setup))
    {
        ep0_stall();
        return hal::error::k_invalid;
    }

    switch (setup.b_request)
    {
        case usb::k_req_get_descriptor: return ep0_handle_get_descriptor(setup);
        case usb::k_req_set_address:
        {
            const std::uint8_t addr = static_cast<std::uint8_t>(setup.w_value & 0x7FU);
            m_ep0_deferred_address = addr;
            write_usb(k_device_addr,
                      (static_cast<std::uint32_t>(addr) << k_dev_addr_shift) | k_dev_addr_usb_adra);
            return ep0_send_zlp();
        }
        case usb::k_req_set_configuration:
        {
            const std::uint8_t cfg = static_cast<std::uint8_t>(setup.w_value & 0xFFU);
            if (cfg > 1U)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            m_ep0_config_value = cfg;
            const std::int32_t st = (cfg == 1U) ? bulk_init(1U) : bulk_deinit(1U);
            if (st != hal::error::k_ok)
            {
                ep0_stall();
                return st;
            }
            return ep0_send_zlp();
        }
        case usb::k_req_get_configuration:
        {
            const std::uint8_t cfg = m_ep0_config_value;
            return ep0_send_data(&cfg, 1U);
        }
        case usb::k_req_get_status:
        {
            std::uint8_t status[2] = {0U, 0U};
            const std::uint8_t rec = setup.bm_request_type & k_recipient_mask;
            if (rec == k_recipient_endpoint)
            {
                if ((setup.w_index & 0x7FU) == 0U && (setup.w_index & 0xFF70U) == 0U)
                {
                    status[0] = m_ep0_stalled ? 1U : 0U;
                }
                else if ((setup.w_index & 0x7FU) == 1U && (setup.w_index & 0xFF70U) == 0U)
                {
                    status[0] = bulk_is_halted(1U, (setup.w_index & 0x80U) != 0U) ? 1U : 0U;
                }
                else
                {
                    ep0_stall();
                    return hal::error::k_invalid;
                }
            }
            return ep0_send_data(status, 2U);
        }
        case usb::k_req_get_interface:
        {
            if (setup.w_index != 0U)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            const std::uint8_t alt = 0U;
            return ep0_send_data(&alt, 1U);
        }
        case usb::k_req_set_interface:
            if (setup.w_index != 0U || setup.w_value != 0U)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            return ep0_send_zlp();
        case usb::k_req_clear_feature: return ep0_handle_feature(setup, false);
        case usb::k_req_set_feature: return ep0_handle_feature(setup, true);
        default: ep0_stall(); return hal::error::k_invalid;
    }
}

std::int32_t chipidea_device::ep0_send_data(const std::uint8_t* data, std::uint16_t len) noexcept
{
    if (len > usb::k_ep0_max_packet || (len > 0U && data == nullptr))
    {
        return hal::error::k_invalid;
    }
    const std::int32_t st = xfer_start(0U, true, data, len);
    if (st != hal::error::k_ok)
    {
        return st;
    }
    m_ep0_state = ep0_state::data_in;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::ep0_send_zlp() noexcept
{
    const std::int32_t st = xfer_start(0U, true, nullptr, 0U);
    if (st != hal::error::k_ok)
    {
        return st;
    }
    m_ep0_state = ep0_state::status_in;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::ep0_poll_in_complete() noexcept
{
    if (m_ep0_state != ep0_state::data_in && m_ep0_state != ep0_state::status_in)
    {
        return hal::error::k_no_data;
    }
    const xfer_state st = xfer_poll(0U, true, nullptr);
    if (st == xfer_state::idle || st == xfer_state::active)
    {
        return hal::error::k_no_data;
    }
    if (st == xfer_state::error)
    {
        m_ep0_state = ep0_state::idle;
        return hal::error::k_io;
    }
    if (m_ep0_state == ep0_state::data_in)
    {
        return ep0_arm_status_out();
    }
    m_ep0_state = ep0_state::idle;
    return hal::error::k_ok;
}

void chipidea_device::ep0_handle_in_interrupt() noexcept
{
    [[maybe_unused]] const std::int32_t ign = ep0_poll_in_complete();
}

std::int32_t chipidea_device::ep0_handle_status_out() noexcept
{
    if (m_ep0_state != ep0_state::status_out)
    {
        return hal::error::k_no_data;
    }
    const xfer_state st = xfer_poll(0U, false, nullptr);
    if (st == xfer_state::idle || st == xfer_state::active)
    {
        return hal::error::k_no_data;
    }
    m_ep0_state = ep0_state::idle;
    return (st == xfer_state::done) ? hal::error::k_ok : hal::error::k_io;
}

void chipidea_device::ep0_stall() noexcept
{
    xfer_cancel(0U, true);
    xfer_cancel(0U, false);
    write_usb(k_endpt_ctrl0, read_usb(k_endpt_ctrl0) | k_ctrl_rx_stall | k_ctrl_tx_stall);
    m_ep0_stalled = true;
    m_ep0_state = ep0_state::stalled;
}

void chipidea_device::ep0_reset() noexcept
{
    xfer_cancel(0U, true);
    xfer_cancel(0U, false);
    write_usb(k_endpt_ctrl0, read_usb(k_endpt_ctrl0) & ~(k_ctrl_rx_stall | k_ctrl_tx_stall));
    m_ep0_state = ep0_state::idle;
    m_ep0_stalled = false;
    m_ep0_config_value = 0U;
    m_ep0_deferred_address = 0U;
}

// ── Bulk Engine ─────────────────────────────────────────────────────────────

void chipidea_device::bulk_service_out(std::uint8_t ep_num) noexcept
{
    if (!m_bulk_initialized[ep_num - 1U] || m_bulk_out_halted[ep_num - 1U])
    {
        return;
    }
    std::uint16_t got = 0U;
    const xfer_state st = xfer_poll(ep_num, false, &got);
    if (st == xfer_state::done && got > 0U)
    {
        [[maybe_unused]] const std::int32_t q_ign =
            bulk_queue_received_packet(ep_num, m_arena.ep_bufs[qh_index(ep_num, false)], got);
    }
    if (st == xfer_state::done || st == xfer_state::error || st == xfer_state::idle)
    {
        [[maybe_unused]] const std::int32_t r_ign = bulk_rearm_out(ep_num);
    }
}

void chipidea_device::bulk_service_in(std::uint8_t ep_num) noexcept
{
    if (m_bulk_initialized[ep_num - 1U])
    {
        [[maybe_unused]] const xfer_state st = xfer_poll(ep_num, true, nullptr);
    }
}

std::int32_t chipidea_device::bulk_init(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    xfer_cancel(ep_num, false);
    xfer_cancel(ep_num, true);
    write_usb(k_endpt_ctrl0 + (4U * ep_num), k_ctrl_rx_enable | k_ctrl_tx_enable |
                                                 k_ctrl_rx_toggle_reset | k_ctrl_tx_toggle_reset |
                                                 (k_ep_type_bulk << k_ctrl_rx_type_shift) |
                                                 (k_ep_type_bulk << k_ctrl_tx_type_shift));
    m_bulk_initialized[ep_num - 1U] = true;
    m_bulk_in_halted[ep_num - 1U] = false;
    m_bulk_out_halted[ep_num - 1U] = false;
    m_rx_head = 0U;
    m_rx_tail = 0U;
    m_rx_count = 0U;
    return bulk_rearm_out(ep_num);
}

std::int32_t chipidea_device::bulk_deinit(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    xfer_cancel(ep_num, false);
    xfer_cancel(ep_num, true);
    write_usb(k_endpt_ctrl0 + (4U * ep_num), 0U);
    m_bulk_initialized[ep_num - 1U] = false;
    m_bulk_in_halted[ep_num - 1U] = false;
    m_bulk_out_halted[ep_num - 1U] = false;
    m_rx_head = 0U;
    m_rx_tail = 0U;
    m_rx_count = 0U;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::bulk_send(std::uint8_t ep_num, const std::uint8_t* data,
                                        std::uint16_t len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || len > usb::k_bulk_max_packet ||
        (len > 0U && data == nullptr) || !m_bulk_initialized[ep_num - 1U] ||
        m_bulk_in_halted[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    bulk_service_in(ep_num);
    if (xfer_pending(ep_num, true))
    {
        return hal::error::k_busy;
    }
    return xfer_start(ep_num, true, data, len);
}

std::int32_t chipidea_device::bulk_receive(std::uint8_t ep_num, std::uint8_t* buf,
                                           std::uint16_t max_len, std::uint16_t* out_len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || buf == nullptr || out_len == nullptr ||
        !m_bulk_initialized[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    *out_len = 0U;
    bulk_service_out(ep_num);
    for (std::uint8_t i = 0U; i < m_rx_count; ++i)
    {
        const std::uint8_t idx = static_cast<std::uint8_t>((m_rx_head + i) % k_rx_queue_depth);
        if (m_rx_queue[idx].ep_num != ep_num)
        {
            continue;
        }
        const std::uint16_t pkt_len = m_rx_queue[idx].len;
        if (pkt_len > max_len)
        {
            return hal::error::k_invalid;
        }
        if (pkt_len > 0U)
        {
            std::memcpy(buf, m_rx_queue[idx].data, pkt_len);
        }
        *out_len = pkt_len;
        for (std::uint8_t s = i; static_cast<std::uint8_t>(s + 1U) < m_rx_count; ++s)
        {
            const std::uint8_t dst = static_cast<std::uint8_t>((m_rx_head + s) % k_rx_queue_depth);
            const std::uint8_t src =
                static_cast<std::uint8_t>((m_rx_head + s + 1U) % k_rx_queue_depth);
            m_rx_queue[dst] = m_rx_queue[src];
        }
        --m_rx_count;
        m_rx_tail = static_cast<std::uint8_t>((m_rx_head + m_rx_count) % k_rx_queue_depth);
        [[maybe_unused]] const std::int32_t rearm_ign = bulk_rearm_out(ep_num);
        return hal::error::k_ok;
    }
    return hal::error::k_no_data;
}

std::int32_t chipidea_device::bulk_queue_received_packet(std::uint8_t ep_num,
                                                         const std::uint8_t* data,
                                                         std::uint16_t len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || len > usb::k_bulk_max_packet ||
        (len > 0U && data == nullptr) || !m_bulk_initialized[ep_num - 1U] ||
        m_rx_count >= k_rx_queue_depth)
    {
        return hal::error::k_invalid;
    }
    rx_packet& slot = m_rx_queue[m_rx_tail];
    slot.ep_num = ep_num;
    slot.len = len;
    if (len > 0U)
    {
        std::memcpy(slot.data, data, len);
    }
    m_rx_tail = static_cast<std::uint8_t>((m_rx_tail + 1U) % k_rx_queue_depth);
    ++m_rx_count;
    return hal::error::k_ok;
}

std::int32_t chipidea_device::bulk_rearm_out(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U] ||
        m_bulk_out_halted[ep_num - 1U] || xfer_pending(ep_num, false) ||
        m_rx_count >= k_rx_queue_depth)
    {
        return (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U] ||
                m_bulk_out_halted[ep_num - 1U])
                   ? hal::error::k_invalid
                   : hal::error::k_ok;
    }
    return xfer_start(ep_num, false, nullptr, usb::k_bulk_max_packet);
}

void chipidea_device::bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U])
    {
        return;
    }
    if (in_endpoint)
    {
        m_bulk_in_halted[ep_num - 1U] = halted;
    }
    else
    {
        m_bulk_out_halted[ep_num - 1U] = halted;
    }
    const std::uint32_t ctrl_off = k_endpt_ctrl0 + (4U * ep_num);
    if (halted)
    {
        xfer_cancel(ep_num, in_endpoint);
        const std::uint32_t bit = in_endpoint ? k_ctrl_tx_stall : k_ctrl_rx_stall;
        write_usb(ctrl_off, read_usb(ctrl_off) | bit);
        return;
    }
    std::uint32_t v = read_usb(ctrl_off);
    if (in_endpoint)
    {
        v &= ~k_ctrl_tx_stall;
        v |= k_ctrl_tx_toggle_reset;
    }
    else
    {
        v &= ~k_ctrl_rx_stall;
        v |= k_ctrl_rx_toggle_reset;
    }
    write_usb(ctrl_off, v);
}

bool chipidea_device::bulk_is_halted(std::uint8_t ep_num, bool in_endpoint) const noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return false;
    }
    return in_endpoint ? m_bulk_in_halted[ep_num - 1U] : m_bulk_out_halted[ep_num - 1U];
}

std::int32_t chipidea_device::bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    bulk_set_halt(ep_num, in_endpoint, false);
    if (!in_endpoint)
    {
        return bulk_rearm_out(ep_num);
    }
    return hal::error::k_ok;
}

bool chipidea_device::bulk_tx_ready(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U] ||
        m_bulk_in_halted[ep_num - 1U])
    {
        return false;
    }
    bulk_service_in(ep_num);
    return !xfer_pending(ep_num, true);
}

void chipidea_device::bulk_handle_in_interrupt() noexcept
{
    bulk_service_out(1U);
    bulk_service_in(1U);
}

} // namespace drivers
} // namespace hephaestus
