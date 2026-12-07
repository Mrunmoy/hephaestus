// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_chipidea.hpp"
#include "hephaestus/drivers/usb_msc_legacy.hpp"

#include <cstdint>
#include <cstring>

namespace hephaestus
{
namespace drivers
{
namespace
{

constexpr std::uint32_t k_cmd = 0x140U;
constexpr std::uint32_t k_sts = 0x144U;
constexpr std::uint32_t k_intr = 0x148U;
constexpr std::uint32_t k_async_list = 0x158U;
constexpr std::uint32_t k_ulpi_view = 0x170U;
constexpr std::uint32_t k_port_sc = 0x184U;
constexpr std::uint32_t k_mode = 0x1A8U;

constexpr std::uint32_t k_ulpi_rw = 1U << 29U;
constexpr std::uint32_t k_ulpi_run = 1U << 30U;
constexpr std::uint32_t k_ulpi_wake = 1U << 31U;

constexpr std::uint32_t k_cmd_rs = 1U << 0U;
constexpr std::uint32_t k_cmd_rst = 1U << 1U;
constexpr std::uint32_t k_cmd_ase = 1U << 5U;
constexpr std::uint32_t k_sts_hch = 1U << 12U;
constexpr std::uint32_t k_sts_ass = 1U << 15U;
constexpr std::uint32_t k_mode_host = 0x3U;

constexpr std::uint32_t k_port_ccs = 1U << 0U;
constexpr std::uint32_t k_port_csc = 1U << 1U;
constexpr std::uint32_t k_port_pe = 1U << 2U;
constexpr std::uint32_t k_port_pec = 1U << 3U;
constexpr std::uint32_t k_port_pr = 1U << 8U;
constexpr std::uint32_t k_port_pp = 1U << 12U;
constexpr std::uint32_t k_port_w1c = k_port_csc | k_port_pec | (1U << 5U);

constexpr std::uint32_t k_td_terminate = 1U;
// EHCI §3.3.1 bits [2:1]: 01b is a queue head. 10b is an siTD.
constexpr std::uint32_t k_qh_type_qh = 1U << 1U;

constexpr std::uint32_t k_tok_xact = 1U << 3U;
constexpr std::uint32_t k_tok_babble = 1U << 4U;
constexpr std::uint32_t k_tok_db_err = 1U << 5U;
constexpr std::uint32_t k_tok_halted = 1U << 6U;
constexpr std::uint32_t k_tok_active = 1U << 7U;
constexpr std::uint32_t k_tok_pid_out = 0U << 8U;
constexpr std::uint32_t k_tok_pid_in = 1U << 8U;
constexpr std::uint32_t k_tok_pid_setup = 2U << 8U;
constexpr std::uint32_t k_tok_cerr_shift = 10U;
constexpr std::uint32_t k_tok_ioc = 1U << 15U;
constexpr std::uint32_t k_tok_dt = 1U << 31U;

constexpr std::uint8_t k_req_get_descriptor = 6U;
constexpr std::uint8_t k_req_set_address = 5U;
constexpr std::uint8_t k_req_set_configuration = 9U;
constexpr std::uint8_t k_desc_device = 1U;
constexpr std::uint8_t k_desc_config = 2U;
} // namespace

std::uint32_t chipidea_host::read_usb(std::uint32_t off) const noexcept
{
    return (m_env.bus != nullptr) ? m_env.bus->read32(m_cfg.usb_base, off) : 0U;
}

void chipidea_host::write_usb(std::uint32_t off, std::uint32_t val) const noexcept
{
    if (m_env.bus != nullptr)
    {
        m_env.bus->write32(m_cfg.usb_base, off, val);
    }
}

bool chipidea_host::wait_usb(std::uint32_t off, std::uint32_t mask, bool set,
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
        const std::uint32_t v = read_usb(off);
        if (set ? ((v & mask) != 0U) : ((v & mask) == 0U))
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

void chipidea_host::delay_us(std::uint32_t us) const noexcept
{
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(us);
    }
}

bool chipidea_host::ulpi_read(std::uint8_t addr, std::uint8_t* value) const noexcept
{
    if (value == nullptr)
    {
        return false;
    }
    write_usb(k_ulpi_view, k_ulpi_wake);
    [[maybe_unused]] const bool w = wait_usb(k_ulpi_view, k_ulpi_wake, false, 5U);
    write_usb(k_ulpi_view, (static_cast<std::uint32_t>(addr) << 16U) | k_ulpi_run);
    if (!wait_usb(k_ulpi_view, k_ulpi_run, false, 20U))
    {
        return false;
    }
    *value = static_cast<std::uint8_t>((read_usb(k_ulpi_view) >> 8U) & 0xFFU);
    return true;
}

bool chipidea_host::ulpi_write(std::uint8_t addr, std::uint8_t value) const noexcept
{
    write_usb(k_ulpi_view, k_ulpi_wake);
    [[maybe_unused]] const bool w = wait_usb(k_ulpi_view, k_ulpi_wake, false, 5U);
    write_usb(k_ulpi_view, (static_cast<std::uint32_t>(addr) << 16U) | k_ulpi_rw | k_ulpi_run |
                               static_cast<std::uint32_t>(value));
    return wait_usb(k_ulpi_view, k_ulpi_run, false, 20U);
}

void chipidea_host::probe_ulpi_id() noexcept
{
    std::uint8_t id0 = 0U;
    std::uint8_t id1 = 0U;
    std::uint8_t id2 = 0U;
    std::uint8_t id3 = 0U;
    if (ulpi_read(0x00U, &id0) && ulpi_read(0x01U, &id1) && ulpi_read(0x02U, &id2) &&
        ulpi_read(0x03U, &id3))
    {
        m_ulpi_id = (static_cast<std::uint32_t>(id0) << 24U) |
                    (static_cast<std::uint32_t>(id1) << 16U) |
                    (static_cast<std::uint32_t>(id2) << 8U) | id3;
    }
    else
    {
        m_ulpi_id = 0xFFFFFFFFU;
    }
}

void chipidea_host::force_ulpi_vbus() noexcept
{
    std::uint8_t otg = 0U;
    std::uint8_t fn = 0U;
    if (ulpi_read(0x0AU, &otg))
    {
        otg = static_cast<std::uint8_t>(otg | (1U << 5U) | (1U << 6U));
        [[maybe_unused]] const bool w_ok = ulpi_write(0x0AU, otg) && ulpi_read(0x0AU, &otg);
    }
    else
    {
        [[maybe_unused]] const bool s_ok =
            ulpi_write(0x0BU, static_cast<std::uint8_t>((1U << 5U) | (1U << 6U)));
    }
    if (ulpi_read(0x04U, &fn))
    {
        fn = static_cast<std::uint8_t>(fn | (1U << 6U));
        [[maybe_unused]] const bool f_ok = ulpi_write(0x04U, fn) && ulpi_read(0x04U, &fn);
    }
    m_last_token = (static_cast<std::uint32_t>(fn) << 8U) | otg;
}

std::int32_t chipidea_host::controller_reset() const noexcept
{
    write_usb(k_cmd, k_cmd_rst);
    if (!wait_usb(k_cmd, k_cmd_rst, false, 100U))
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

void chipidea_host::write_port_sc(std::uint32_t set_bits, std::uint32_t clear_bits) noexcept
{
    std::uint32_t v = read_usb(k_port_sc);
    v &= ~(k_port_w1c | clear_bits);
    v |= set_bits;
    write_usb(k_port_sc, v);
    m_last_port_sc = read_usb(k_port_sc);
}

void chipidea_host::clear_port_change() noexcept
{
    const std::uint32_t v = read_usb(k_port_sc);
    write_usb(k_port_sc, (v & ~k_port_w1c) | (v & k_port_w1c));
    m_last_port_sc = read_usb(k_port_sc);
}

void chipidea_host::qtd_init(chipidea_ehci_qtd* td, std::uint32_t pid, std::uint8_t* data,
                             std::uint32_t len, bool dt) const noexcept
{
    std::memset(td, 0, sizeof(*td));
    td->next = k_td_terminate;
    td->alt_next = k_td_terminate;
    std::uint32_t tok =
        k_tok_active | k_tok_ioc | pid | (3U << k_tok_cerr_shift) | ((len & 0x7FFFU) << 16U);
    if (dt)
    {
        tok |= k_tok_dt;
    }
    td->token = tok;
    if (data != nullptr && len > 0U)
    {
        const std::uintptr_t pa = reinterpret_cast<std::uintptr_t>(data);
        td->buffer[0] = static_cast<std::uint32_t>(pa);
        for (std::uint32_t i = 1U; i < 5U; ++i)
        {
            const std::uintptr_t page =
                (pa & ~std::uintptr_t{0xFFFU}) + (static_cast<std::uintptr_t>(i) * 0x1000U);
            td->buffer[i] = static_cast<std::uint32_t>(page);
        }
        if (m_env.cache != nullptr)
        {
            m_env.cache->clean_for_device(pa, len);
        }
    }
}

void chipidea_host::qh_prepare(std::uint8_t addr, std::uint8_t ep, std::uint16_t mps,
                               bool eps_control) noexcept
{
    std::memset(m_arena.qh, 0, sizeof(*m_arena.qh));
    const std::uintptr_t qh_pa = reinterpret_cast<std::uintptr_t>(m_arena.qh);
    m_arena.qh->horiz_link = static_cast<std::uint32_t>(qh_pa) | k_qh_type_qh;
    std::uint32_t eps = 2U;
    if ((read_usb(k_port_sc) & (3U << 26U)) == 0U)
    {
        eps = 0U;
    }
    std::uint32_t chars = (static_cast<std::uint32_t>(mps) << 16U) | (1U << 15U) | (1U << 14U) |
                          (eps << 12U) | (static_cast<std::uint32_t>(ep) << 8U) |
                          static_cast<std::uint32_t>(addr);
    if (eps_control)
    {
        chars |= (1U << 27U);
    }
    m_arena.qh->ep_chars = chars;
    m_arena.qh->ep_caps = (1U << 30U);
    m_arena.qh->next_qtd = k_td_terminate;
    m_arena.qh->alt_next = k_td_terminate;
}

std::int32_t chipidea_host::run_qtds(chipidea_ehci_qtd* first, std::uint32_t count,
                                     std::uint32_t timeout_ms) noexcept
{
    if (m_async_held)
    {
        return hal::error::k_io;
    }
    for (std::uint32_t i = 0U; i + 1U < count; ++i)
    {
        first[i].next =
            static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&first[i + 1U]));
    }
    first[count - 1U].next = k_td_terminate;

    m_arena.qh->next_qtd = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(first));
    m_arena.qh->token = 0U;
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.qh),
                                      sizeof(*m_arena.qh));
        for (std::uint32_t i = 0U; i < count; ++i)
        {
            m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(&first[i]),
                                          sizeof(chipidea_ehci_qtd));
        }
    }

    write_usb(k_async_list,
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(m_arena.qh)));
    write_usb(k_cmd, read_usb(k_cmd) | k_cmd_ase | k_cmd_rs);

    const std::uint64_t t0 = m_env.clock != nullptr ? m_env.clock->now_us() : 0U;
    const std::uint64_t budget = static_cast<std::uint64_t>(timeout_ms) * 1000U;
    std::uint64_t spins = static_cast<std::uint64_t>(timeout_ms) * 20000ULL + 1ULL;
    if (spins > 2000000ULL)
    {
        spins = 2000000ULL;
    }
    bool finished = false;
    while (spins != 0U)
    {
        if (m_env.cache != nullptr)
        {
            m_env.cache->invalidate_from_device(
                reinterpret_cast<std::uintptr_t>(&first[count - 1U]), sizeof(chipidea_ehci_qtd));
        }
        [[maybe_unused]] const std::uint32_t dummy_sts = read_usb(k_sts);
        if ((first[count - 1U].token & k_tok_active) == 0U)
        {
            finished = true;
            break;
        }
        if (m_env.clock != nullptr && t0 != 0U && (m_env.clock->now_us() - t0) > budget)
        {
            break;
        }
        --spins;
    }

    if (!finished)
    {
        m_last_token = first[count - 1U].token;
        write_usb(k_cmd, read_usb(k_cmd) & ~k_cmd_ase);
        const bool schedule_off = wait_usb(k_sts, k_sts_ass, false, 2U);
        if (!schedule_off)
        {
            m_async_held = true;
            return hal::error::k_io;
        }
        first[count - 1U].token &= ~k_tok_active;
        return hal::error::k_timed_out;
    }

    for (std::uint32_t i = 0U; i < count; ++i)
    {
        if (m_env.cache != nullptr)
        {
            m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(&first[i]),
                                                sizeof(chipidea_ehci_qtd));
        }
        m_last_token = first[i].token;
        if ((first[i].token & (k_tok_halted | k_tok_babble | k_tok_db_err | k_tok_xact)) != 0U)
        {
            return hal::error::k_io;
        }
        if ((first[i].token & k_tok_active) != 0U)
        {
            return hal::error::k_timed_out;
        }
    }
    return hal::error::k_ok;
}

std::int32_t chipidea_host::control_xfer(const hal::usb_setup_packet& setup, void* data,
                                         std::uint16_t len) noexcept
{
    m_arena.setup_buf[0] = setup.bm_request_type;
    m_arena.setup_buf[1] = setup.b_request;
    m_arena.setup_buf[2] = static_cast<std::uint8_t>(setup.w_value);
    m_arena.setup_buf[3] = static_cast<std::uint8_t>(setup.w_value >> 8U);
    m_arena.setup_buf[4] = static_cast<std::uint8_t>(setup.w_index);
    m_arena.setup_buf[5] = static_cast<std::uint8_t>(setup.w_index >> 8U);
    m_arena.setup_buf[6] = static_cast<std::uint8_t>(setup.w_length);
    m_arena.setup_buf[7] = static_cast<std::uint8_t>(setup.w_length >> 8U);
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.setup_buf), 8U);
    }

    qh_prepare(m_addr, 0U, m_ep0_mps, true);

    const bool data_in = (setup.bm_request_type & 0x80U) != 0U;
    std::uint32_t n = 0U;
    qtd_init(&m_arena.qtds[n++], k_tok_pid_setup, m_arena.setup_buf, 8U, false);

    if (len != 0U && data != nullptr)
    {
        if (len > chipidea_host_arena::k_ctrl_buf_size)
        {
            return hal::error::k_invalid;
        }
        if (!data_in)
        {
            std::memcpy(m_arena.ctrl_buf, data, len);
        }
        qtd_init(&m_arena.qtds[n++], data_in ? k_tok_pid_in : k_tok_pid_out, m_arena.ctrl_buf, len,
                 true);
    }

    const bool status_in = !(data_in && len != 0U);
    qtd_init(&m_arena.qtds[n++], status_in ? k_tok_pid_in : k_tok_pid_out, nullptr, 0U, true);

    const std::int32_t st = run_qtds(m_arena.qtds, n, 2000U);
    if (st != hal::error::k_ok)
    {
        return st;
    }
    if (data_in && len != 0U && data != nullptr)
    {
        if (m_env.cache != nullptr)
        {
            m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(m_arena.ctrl_buf),
                                                len);
        }
        std::memcpy(data, m_arena.ctrl_buf, len);
    }
    return hal::error::k_ok;
}

std::int32_t chipidea_host::bulk_xfer(std::uint8_t ep, bool in, std::uint8_t* data,
                                      std::uint32_t len, std::uint8_t* toggle,
                                      std::uint16_t mps) noexcept
{
    if (len == 0U)
    {
        return hal::error::k_ok;
    }
    if (data == nullptr)
    {
        return hal::error::k_invalid;
    }

    qh_prepare(m_addr, ep, mps, false);
    const std::uint16_t max_chunk = mps <= chipidea_host_arena::k_bulk_bounce_size
                                        ? mps
                                        : chipidea_host_arena::k_bulk_bounce_size;
    std::uint32_t offset = 0U;
    while (offset < len)
    {
        const std::uint32_t rem = len - offset;
        const std::uint32_t chunk = rem > max_chunk ? max_chunk : rem;
        if (!in)
        {
            std::memcpy(m_arena.bulk_bounce, data + offset, chunk);
        }
        qtd_init(&m_arena.qtds[0], in ? k_tok_pid_in : k_tok_pid_out, m_arena.bulk_bounce, chunk,
                 *toggle != 0U);
        const std::int32_t st = run_qtds(m_arena.qtds, 1U, 3000U);
        if (st != hal::error::k_ok)
        {
            return st;
        }
        if (m_env.cache != nullptr)
        {
            m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(&m_arena.qtds[0]),
                                                sizeof(chipidea_ehci_qtd));
        }
        const std::uint32_t left = (m_arena.qtds[0].token >> 16U) & 0x7FFFU;
        const std::uint32_t got = left <= chunk ? (chunk - left) : chunk;
        if (in && got > 0U)
        {
            if (m_env.cache != nullptr)
            {
                m_env.cache->invalidate_from_device(
                    reinterpret_cast<std::uintptr_t>(m_arena.bulk_bounce), got);
            }
            std::memcpy(data + offset, m_arena.bulk_bounce, got);
        }
        *toggle ^= 1U;
        offset += got;
        if (in && got < chunk)
        {
            break;
        }
    }
    return static_cast<std::int32_t>(offset);
}

std::int32_t chipidea_host::init() noexcept
{
    if (m_env.bus == nullptr || m_arena.qh == nullptr || m_arena.qtds == nullptr ||
        m_arena.setup_buf == nullptr || m_arena.ctrl_buf == nullptr ||
        m_arena.bulk_bounce == nullptr)
    {
        return hal::error::k_invalid;
    }
    stop();

    m_hooks.enable_controller_clock(*m_env.bus, m_cfg);
    if (m_env.clock != nullptr)
    {
        m_hooks.reset_board_phy(*m_env.bus, m_cfg, *m_env.clock);
    }
    delay_us(1000U);

    const std::int32_t st = controller_reset();
    if (st != hal::error::k_ok)
    {
        return st;
    }

    write_usb(k_mode, k_mode_host);
    write_usb(k_intr, 0U);
    write_usb(k_sts, 0xFFFFFFFFU);

    qh_prepare(0U, 0U, 64U, true);
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(m_arena.qh),
                                      sizeof(*m_arena.qh));
    }
    write_usb(k_async_list,
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(m_arena.qh)));
    write_usb(k_cmd, k_cmd_rs | k_cmd_ase);
    delay_us(1000U);

    write_port_sc(k_port_pp, 0U);
    force_ulpi_vbus();
    delay_us(50000U);
    probe_ulpi_id();

    m_ready = true;
    m_present = false;
    m_addr = 0U;
    m_ep0_mps = 64U;
    m_bulk_out_toggle = 0U;
    m_bulk_in_toggle = 0U;
    m_msc = {};
    m_last_port_sc = read_usb(k_port_sc);
    return hal::error::k_ok;
}

void chipidea_host::stop() noexcept
{
    if (m_env.bus != nullptr && (read_usb(k_cmd) & k_cmd_rs) != 0U)
    {
        write_usb(k_cmd, read_usb(k_cmd) & ~(k_cmd_rs | k_cmd_ase));
        [[maybe_unused]] const bool halted = wait_usb(k_sts, k_sts_hch, true, 50U);
    }
    m_ready = false;
    m_present = false;
}

std::int32_t chipidea_host::wait_device(std::uint32_t timeout_ms) noexcept
{
    if (!m_ready)
    {
        return hal::error::k_invalid;
    }
    if (!wait_usb(k_port_sc, k_port_ccs, true, timeout_ms == 0U ? 1U : timeout_ms))
    {
        m_last_port_sc = read_usb(k_port_sc);
        return hal::error::k_timed_out;
    }

    clear_port_change();
    write_port_sc(k_port_pr, 0U);
    delay_us(50000U);
    write_port_sc(0U, k_port_pr);
    delay_us(10000U);

    if (!wait_usb(k_port_sc, k_port_pe, true, 1000U))
    {
        clear_port_change();
        if ((read_usb(k_port_sc) & k_port_ccs) == 0U)
        {
            return hal::error::k_io;
        }
    }

    m_present = true;
    m_addr = 0U;
    m_ep0_mps = 64U;
    return hal::error::k_ok;
}

std::int32_t chipidea_host::enumerate_device(hal::usb_host_device_info* info) noexcept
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

std::int32_t chipidea_host::enumerate_msc(hal::usb_host_msc_info* info) noexcept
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

std::int32_t chipidea_host::configure_bulk_pipe(bool in, std::uint16_t max_packet) noexcept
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

std::int32_t chipidea_host::control(const hal::usb_setup_packet& setup, void* data,
                                    std::uint16_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    return control_xfer(setup, data, len);
}

std::int32_t chipidea_host::bulk_out(std::uint8_t ep, const void* data, std::uint32_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    const std::uint16_t mps = m_bulk_out_mps == 0U ? 64U : m_bulk_out_mps;
    return bulk_xfer(ep, false, const_cast<std::uint8_t*>(static_cast<const std::uint8_t*>(data)),
                     len, &m_bulk_out_toggle, mps);
}

std::int32_t chipidea_host::bulk_in(std::uint8_t ep, void* data, std::uint32_t len) noexcept
{
    if (!m_ready || !m_present)
    {
        return hal::error::k_invalid;
    }
    const std::uint16_t mps = m_bulk_in_mps == 0U ? 64U : m_bulk_in_mps;
    return bulk_xfer(ep, true, static_cast<std::uint8_t*>(data), len, &m_bulk_in_toggle, mps);
}

std::uint32_t chipidea_host::debug_hprt() const noexcept
{
    return m_ready ? read_usb(k_port_sc) : m_last_port_sc;
}

std::uint32_t chipidea_host::debug_hcint(std::uint8_t ch) const noexcept
{
    if (ch == 0U)
    {
        return m_ulpi_id;
    }
    return m_last_token;
}

std::uint32_t chipidea_host::debug_hfnum() const noexcept
{
    return m_ready ? read_usb(k_sts) : 0U;
}

} // namespace drivers
} // namespace hephaestus
