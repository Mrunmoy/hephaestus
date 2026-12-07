// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/gem_driver.hpp"

#include <cstdint>
#include <cstring>

namespace hephaestus
{
namespace drivers
{
namespace
{

constexpr std::uint32_t k_net_ctrl = 0x000U;
constexpr std::uint32_t k_net_cfg = 0x004U;
constexpr std::uint32_t k_net_status = 0x008U;
constexpr std::uint32_t k_dma_cfg = 0x010U;
constexpr std::uint32_t k_tx_status = 0x014U;
constexpr std::uint32_t k_rx_qbar = 0x018U;
constexpr std::uint32_t k_tx_qbar = 0x01CU;
constexpr std::uint32_t k_rx_status = 0x020U;
constexpr std::uint32_t k_isr = 0x024U;
constexpr std::uint32_t k_ier = 0x028U;
constexpr std::uint32_t k_idr = 0x02CU;
constexpr std::uint32_t k_phy_maint = 0x034U;
constexpr std::uint32_t k_hash_bot = 0x080U;
constexpr std::uint32_t k_hash_top = 0x084U;
constexpr std::uint32_t k_spec_addr1_bot = 0x088U;
constexpr std::uint32_t k_spec_addr1_top = 0x08CU;
constexpr std::uint32_t k_stat_frames_tx = 0x108U;
constexpr std::uint32_t k_stat_frames_rx = 0x158U;
constexpr std::uint32_t k_stat_bcast_rx = 0x15CU;
constexpr std::uint32_t k_stat_rx_res_err = 0x1A0U;

constexpr std::uint32_t k_rxsr_buf_not_available = 1U << 0U;
constexpr std::uint32_t k_rxsr_overrun = 1U << 2U;

constexpr std::uint32_t k_nc_rx_en = 1U << 2U;
constexpr std::uint32_t k_nc_tx_en = 1U << 3U;
constexpr std::uint32_t k_nc_mgmt_en = 1U << 4U;
constexpr std::uint32_t k_nc_clear_stats = 1U << 5U;
constexpr std::uint32_t k_nc_start_tx = 1U << 9U;

constexpr std::uint32_t k_ns_phy_idle = 1U << 2U;

constexpr std::uint32_t k_net_cfg_speed100 = 1U << 0U;
constexpr std::uint32_t k_net_cfg_fd = 1U << 1U;
constexpr std::uint32_t k_net_cfg_copy_all = 1U << 4U;
constexpr std::uint32_t k_net_cfg_rx1536 = 1U << 8U;
constexpr std::uint32_t k_net_cfg_gbe = 1U << 10U;
constexpr std::uint32_t k_net_cfg_fcs_rem = 1U << 17U;
constexpr std::uint32_t k_net_cfg_clk_div48 = 3U << 18U;

constexpr std::uint32_t k_pm_clause22 = 1U << 30U;
constexpr std::uint32_t k_pm_write = 0x1U << 28U;
constexpr std::uint32_t k_pm_read = 0x2U << 28U;
constexpr std::uint32_t k_pm_must10 = 0x2U << 16U;

constexpr std::uint32_t k_gem_irq_all = 0x07FFU;
constexpr std::uint32_t k_probe_bds = 8U;

constexpr std::uint8_t k_reg_bmsr = 1U;
constexpr std::uint8_t k_reg_physid1 = 2U;
constexpr std::uint8_t k_reg_physid2 = 3U;
constexpr std::uint8_t k_reg_iner = 18U;
constexpr std::uint8_t k_reg_insr = 19U;
constexpr std::uint16_t k_bmsr_link = 1U << 2U;
constexpr std::uint16_t k_iner_link_change = 1U << 10U;
constexpr std::uint16_t k_realtek_oui_msb = 0x001CU;

constexpr std::uint32_t k_tx_used = 1U << 31U;
constexpr std::uint32_t k_tx_wrap = 1U << 30U;
constexpr std::uint32_t k_tx_last = 1U << 15U;
constexpr std::uint32_t k_tx_len_mask = 0x3FFFU;

constexpr std::uint32_t k_rx_own = 1U << 0U;
constexpr std::uint32_t k_rx_wrap = 1U << 1U;
constexpr std::uint32_t k_rx_eof = 1U << 15U;
constexpr std::uint32_t k_rx_len_mask = 0x1FFFU;

constexpr std::uint32_t k_addr_align_mask = 0x3U;

} // namespace

std::uint32_t zynq_gem::read_gem(std::uint32_t off) const noexcept
{
    if (m_env.bus == nullptr)
    {
        return 0U;
    }
    return m_env.bus->read32(m_desc.gem_base, off);
}

void zynq_gem::write_gem(std::uint32_t off, std::uint32_t val) const noexcept
{
    if (m_env.bus == nullptr)
    {
        return;
    }
    m_env.bus->write32(m_desc.gem_base, off, val);
}

bool zynq_gem::wait_phy_idle() const noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.phy_poll_timeout; ++i)
    {
        if ((read_gem(k_net_status) & k_ns_phy_idle) != 0U)
        {
            return true;
        }
    }
    return false;
}

std::int32_t zynq_gem::phy_read_raw(std::uint8_t phy_addr, std::uint8_t reg_num,
                                    std::uint16_t* val) const noexcept
{
    if (!wait_phy_idle())
    {
        return hal::error::k_timed_out;
    }
    const std::uint32_t cmd = k_pm_clause22 | k_pm_read | k_pm_must10 |
                              (static_cast<std::uint32_t>(phy_addr) << 23U) |
                              (static_cast<std::uint32_t>(reg_num) << 18U);
    write_gem(k_phy_maint, cmd);
    if (!wait_phy_idle())
    {
        return hal::error::k_timed_out;
    }
    *val = static_cast<std::uint16_t>(read_gem(k_phy_maint) & 0xFFFFU);
    return hal::error::k_ok;
}

std::int32_t zynq_gem::phy_write_raw(std::uint8_t phy_addr, std::uint8_t reg_num,
                                     std::uint16_t val) const noexcept
{
    if (!wait_phy_idle())
    {
        return hal::error::k_timed_out;
    }
    const std::uint32_t cmd = k_pm_clause22 | k_pm_write | k_pm_must10 |
                              (static_cast<std::uint32_t>(phy_addr) << 23U) |
                              (static_cast<std::uint32_t>(reg_num) << 18U) | val;
    write_gem(k_phy_maint, cmd);
    if (!wait_phy_idle())
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

bool zynq_gem::probe_phy_addr(std::uint8_t addr) noexcept
{
    std::uint16_t id1 = 0U;
    std::uint16_t id2 = 0U;
    if (phy_read_raw(addr, k_reg_physid1, &id1) != hal::error::k_ok ||
        phy_read_raw(addr, k_reg_physid2, &id2) != hal::error::k_ok)
    {
        return false;
    }
    if (id1 == 0U || id1 == 0xFFFFU || id2 == 0U || id2 == 0xFFFFU)
    {
        return false;
    }
    m_phy_addr = addr;
    return true;
}

void zynq_gem::apply_mac_speed_from_phy() noexcept
{
    if (m_phy_addr == k_phy_addr_unset || m_env.bus == nullptr)
    {
        return;
    }

    std::uint32_t cfg =
        k_net_cfg_fcs_rem | k_net_cfg_clk_div48 | k_net_cfg_rx1536 | k_net_cfg_copy_all;

    write_gem(k_hash_bot, 0U);
    write_gem(k_hash_top, 0U);

    std::uint16_t speed_code = 1U;
    bool full_duplex = true;
    if (!m_hooks.phy_read_speed_duplex(m_phy_addr, speed_code, full_duplex))
    {
        speed_code = 1U;
        full_duplex = true;
    }
    if (full_duplex)
    {
        cfg |= k_net_cfg_fd;
    }
    if (speed_code == 2U)
    {
        cfg |= k_net_cfg_gbe;
    }
    else if (speed_code == 1U)
    {
        cfg |= k_net_cfg_speed100;
    }

    m_hooks.set_tx_ref_clk(*m_env.bus, speed_code);
    write_gem(k_net_cfg, cfg);
}

bool zynq_gem::tx_descriptors_idle() const noexcept
{
    if (m_arena.tx_descs == nullptr)
    {
        return true;
    }
    for (std::uint32_t i = 0U; i < m_arena.ring_size; ++i)
    {
        // UG585 §16.3.2: TX descriptor bit 31 clear means the MAC owns the buffer.
        if ((m_arena.tx_descs[i].status & k_tx_used) == 0U)
        {
            return false;
        }
    }
    return true;
}

void zynq_gem::init_dma_rings() noexcept
{
    for (std::uint32_t i = 0U; i < m_arena.ring_size; ++i)
    {
        m_arena.tx_descs[i].addr =
            static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.tx_bufs[i][0]));
        m_arena.tx_descs[i].status = k_tx_used;
        if (i + 1U == m_arena.ring_size)
        {
            m_arena.tx_descs[i].status |= k_tx_wrap;
        }

        const std::uint32_t rx_pa =
            static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.rx_bufs[i][0]));
        m_arena.rx_descs[i].addr = rx_pa & ~k_addr_align_mask;
        if (i + 1U == m_arena.ring_size)
        {
            m_arena.rx_descs[i].addr |= k_rx_wrap;
        }
        m_arena.rx_descs[i].status = 0U;
    }
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }

    m_tx_head = 0U;
    m_rx_head = 0U;
    m_recv_ok = 0U;
    m_recv_again = 0U;
    m_rx_status_seen = 0U;
    m_rx_buf_na_hits = 0U;
    m_rx_overrun_hits = 0U;
}

void zynq_gem::enable_mac_dma() noexcept
{
    if (m_dma_ready)
    {
        return;
    }

    init_dma_rings();

    std::uint32_t nc = read_gem(k_net_ctrl);
    nc &= ~(k_nc_rx_en | k_nc_tx_en);
    write_gem(k_net_ctrl, nc | k_nc_mgmt_en);

    apply_mac_speed_from_phy();

    // UG585 §16.3.4: RX buf size 1536/64 = 24, TX/RX 4KB PBUF, INCR16 AHB burst.
    write_gem(k_dma_cfg, (24U << 16U) | (1U << 10U) | (3U << 8U) | 0x10U);
    write_gem(k_rx_qbar,
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.rx_descs[0])));
    write_gem(k_tx_qbar,
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.tx_descs[0])));
    write_gem(k_rx_status, 0xFU);
    write_gem(k_tx_status, 0xFFU);

    write_gem(k_net_ctrl, k_nc_mgmt_en | k_nc_clear_stats | k_nc_rx_en | k_nc_tx_en);
    m_dma_ready = true;
}

void zynq_gem::note_rx_status(std::uint32_t rs) noexcept
{
    m_rx_status_seen |= rs;
    if ((rs & k_rxsr_buf_not_available) != 0U)
    {
        ++m_rx_buf_na_hits;
    }
    if ((rs & k_rxsr_overrun) != 0U)
    {
        ++m_rx_overrun_hits;
    }
}

void zynq_gem::publish_link(bool up) noexcept
{
    const int v = up ? 1 : 0;
    if (v == m_last_link)
    {
        return;
    }
    m_last_link = v;
    if (m_on_link_change != nullptr)
    {
        m_on_link_change(up ? hal::gem_link_event::up : hal::gem_link_event::down, m_link_arg);
    }
}

void zynq_gem::observe_link_sample(bool up) noexcept
{
    const int v = up ? 1 : 0;
    if (m_last_link < 0)
    {
        m_stable_candidate = v;
        m_stable_count = k_debounce_ticks;
        publish_link(up);
        return;
    }
    if (v == m_last_link)
    {
        m_stable_candidate = v;
        m_stable_count = 0U;
        return;
    }
    if (v != m_stable_candidate)
    {
        m_stable_candidate = v;
        m_stable_count = 1U;
        return;
    }
    if (m_stable_count < 0xFFU)
    {
        ++m_stable_count;
    }
    if (m_stable_count >= k_debounce_ticks)
    {
        publish_link(up);
        m_stable_count = 0U;
    }
}

std::int32_t zynq_gem::init(std::uint8_t instance) noexcept
{
    if (instance != 0U || m_env.bus == nullptr || m_arena.tx_descs == nullptr ||
        m_arena.rx_descs == nullptr || m_arena.tx_bufs == nullptr || m_arena.rx_bufs == nullptr ||
        m_arena.ring_size == 0U)
    {
        return hal::error::k_invalid;
    }
    if (m_tx_held)
    {
        if (!tx_descriptors_idle())
        {
            return hal::error::k_device_owned;
        }
        m_tx_held = false;
    }

    m_env.bus->clear_bus_fault();
    m_ready = false;
    m_dma_ready = false;
    m_link_watch = false;
    m_last_link = -1;
    m_stable_candidate = -1;
    m_stable_count = 0U;
    m_watch_ticks = 0U;
    m_on_link_change = nullptr;
    m_link_arg = nullptr;
    m_phy_addr = k_phy_addr_unset;

    std::uint32_t mac_bot = 0U;
    std::uint32_t mac_top = 0U;
    m_hooks.read_mac_words(mac_bot, mac_top);

    write_gem(k_net_ctrl, k_nc_mgmt_en);
    write_gem(k_net_cfg, k_net_cfg_clk_div48);
    write_gem(k_spec_addr1_bot, mac_bot);
    write_gem(k_spec_addr1_top, mac_top);
    write_gem(k_idr, k_gem_irq_all);
    [[maybe_unused]] const std::uint32_t isr_clr = read_gem(k_isr);

    if (m_env.bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    m_ready = true;
    static constexpr std::uint8_t k_probe_order[] = {1U, 0U, 2U, 3U, 4U, 5U, 6U, 7U};
    for (const std::uint8_t a : k_probe_order)
    {
        if (probe_phy_addr(a))
        {
            break;
        }
    }

    if (m_phy_addr != k_phy_addr_unset)
    {
        m_hooks.phy_prefer_speed(m_phy_addr);
    }
    enable_mac_dma();
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void zynq_gem::deinit() noexcept
{
    if (!m_ready)
    {
        return;
    }
    link_interrupt_disable();
    write_gem(k_net_ctrl, k_nc_mgmt_en);
    write_gem(k_idr, k_gem_irq_all);
    write_gem(k_isr, k_gem_irq_all);
    if (!tx_descriptors_idle())
    {
        m_tx_held = true;
    }
    m_dma_ready = false;
    m_ready = false;
}

std::int32_t zynq_gem::phy_read(std::uint8_t phy_addr, std::uint8_t reg_num,
                                std::uint16_t* val) noexcept
{
    if (!m_ready || val == nullptr || phy_addr > 31U || reg_num > 31U)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t rc = phy_read_raw(phy_addr, reg_num, val);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (*val == 0xFFFFU || *val == 0x0000U)
    {
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::int32_t zynq_gem::phy_write(std::uint8_t phy_addr, std::uint8_t reg_num,
                                 std::uint16_t val) noexcept
{
    if (!m_ready || phy_addr > 31U || reg_num > 31U)
    {
        return hal::error::k_invalid;
    }
    return phy_write_raw(phy_addr, reg_num, val);
}

bool zynq_gem::link_up(std::uint8_t instance) noexcept
{
    if (!m_ready || instance != 0U || m_phy_addr == k_phy_addr_unset)
    {
        return false;
    }
    // IEEE 802.3 §22.2.4.2: BMSR link-status bit latches low; read twice to sample live state.
    std::uint16_t bmsr = 0U;
    if (phy_read_raw(m_phy_addr, k_reg_bmsr, &bmsr) != hal::error::k_ok ||
        phy_read_raw(m_phy_addr, k_reg_bmsr, &bmsr) != hal::error::k_ok)
    {
        return false;
    }
    return (bmsr & k_bmsr_link) != 0U;
}

void zynq_gem::get_mac(std::uint8_t out[6]) noexcept
{
    if (out == nullptr)
    {
        return;
    }
    std::uint32_t bot = 0U;
    std::uint32_t top = 0U;
    m_hooks.read_mac_words(bot, top);
    out[0] = static_cast<std::uint8_t>(bot & 0xFFU);
    out[1] = static_cast<std::uint8_t>((bot >> 8U) & 0xFFU);
    out[2] = static_cast<std::uint8_t>((bot >> 16U) & 0xFFU);
    out[3] = static_cast<std::uint8_t>((bot >> 24U) & 0xFFU);
    out[4] = static_cast<std::uint8_t>(top & 0xFFU);
    out[5] = static_cast<std::uint8_t>((top >> 8U) & 0xFFU);
}

void zynq_gem::link_interrupt_enable(hal::gem_link_change_fn on_link_change, void* arg) noexcept
{
    if (!m_ready)
    {
        return;
    }
    m_on_link_change = on_link_change;
    m_link_arg = arg;
    m_link_watch = true;
    m_last_link = -1;
    m_stable_candidate = -1;
    m_stable_count = 0U;

    if (m_phy_addr != k_phy_addr_unset)
    {
        std::uint16_t id1 = 0U;
        if (phy_read_raw(m_phy_addr, k_reg_physid1, &id1) == hal::error::k_ok &&
            id1 == k_realtek_oui_msb)
        {
            [[maybe_unused]] const std::int32_t ign =
                phy_write_raw(m_phy_addr, k_reg_iner, k_iner_link_change);
        }
    }

    write_gem(k_ier, k_gem_irq_all);
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->enable_line(m_desc.gic_irq, 0xA0U);
    }

    link_poll();
}

void zynq_gem::link_interrupt_disable() noexcept
{
    m_link_watch = false;
    m_on_link_change = nullptr;
    m_link_arg = nullptr;
    write_gem(k_idr, k_gem_irq_all);
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->disable_line(m_desc.gic_irq);
    }
    if (m_phy_addr != k_phy_addr_unset)
    {
        std::uint16_t id1 = 0U;
        if (phy_read_raw(m_phy_addr, k_reg_physid1, &id1) == hal::error::k_ok &&
            id1 == k_realtek_oui_msb)
        {
            [[maybe_unused]] const std::int32_t ign = phy_write_raw(m_phy_addr, k_reg_iner, 0U);
        }
    }
}

void zynq_gem::link_poll() noexcept
{
    if (!m_link_watch || !m_ready)
    {
        return;
    }
    ++m_watch_ticks;
    if (m_phy_addr == k_phy_addr_unset)
    {
        return;
    }
    std::uint16_t bmsr = 0U;
    if (phy_read_raw(m_phy_addr, k_reg_bmsr, &bmsr) != hal::error::k_ok ||
        phy_read_raw(m_phy_addr, k_reg_bmsr, &bmsr) != hal::error::k_ok)
    {
        return;
    }
    std::uint16_t id1 = 0U;
    if (phy_read_raw(m_phy_addr, k_reg_physid1, &id1) == hal::error::k_ok &&
        id1 == k_realtek_oui_msb)
    {
        std::uint16_t insr = 0U;
        if (phy_read_raw(m_phy_addr, k_reg_insr, &insr) != hal::error::k_ok)
        {
            return;
        }
    }
    observe_link_sample((bmsr & k_bmsr_link) != 0U);
}

bool zynq_gem::handle_irq(std::uint32_t gic_id) noexcept
{
    if (gic_id != m_desc.gic_irq || !m_ready)
    {
        return false;
    }
    const std::uint32_t isr = read_gem(k_isr);
    if (isr == 0U)
    {
        return false;
    }
    write_gem(k_isr, isr);
    return true;
}

std::int32_t zynq_gem::send_raw(std::uint8_t instance, const void* frame,
                                std::uint32_t len) noexcept
{
    if (!m_ready || instance != 0U || frame == nullptr || len < 14U ||
        len > gem_dma_arena::k_buf_size)
    {
        return hal::error::k_invalid;
    }
    enable_mac_dma();

    gem_bd* d = &m_arena.tx_descs[m_tx_head];
    for (std::uint32_t spin = 0U; (d->status & k_tx_used) == 0U; ++spin)
    {
        if (spin >= m_desc.tx_spin_timeout)
        {
            return hal::error::k_busy;
        }
        d = &m_arena.tx_descs[m_tx_head];
    }

    std::uint8_t* tx_buf = m_arena.tx_bufs[m_tx_head];
    std::memcpy(tx_buf, frame, len);
    if (m_env.cache != nullptr)
    {
        std::uintptr_t maint_addr = 0U;
        std::size_t maint_size = 0U;
        const auto owner = reinterpret_cast<std::uintptr_t>(tx_buf);
        if (owned_maintenance_span(owner, gem_dma_arena::k_buf_size, owner, len,
                                   m_env.cache->maintenance_line_bytes(), maint_addr,
                                   maint_size) != hal::error::k_ok)
        {
            return hal::error::k_invalid;
        }
        m_env.cache->clean_for_device(maint_addr, maint_size);
    }

    std::uint32_t status = (len & k_tx_len_mask) | k_tx_last;
    if (m_tx_head + 1U == m_arena.ring_size)
    {
        status |= k_tx_wrap;
    }
    d->addr = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(tx_buf));
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }
    d->status = status;
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }

    m_tx_head = (m_tx_head + 1U) % m_arena.ring_size;
    write_gem(k_net_ctrl, read_gem(k_net_ctrl) | k_nc_start_tx);
    return hal::error::k_ok;
}

std::int32_t zynq_gem::recv_raw(std::uint8_t instance, void* frame, std::uint32_t max_len,
                                std::uint32_t* out_len) noexcept
{
    if (!m_ready || instance != 0U || frame == nullptr || out_len == nullptr || max_len == 0U)
    {
        return hal::error::k_invalid;
    }
    enable_mac_dma();

    if (m_env.cache != nullptr)
    {
        m_env.cache->data_memory_barrier();
    }

    if ((m_arena.rx_descs[m_rx_head].addr & k_rx_own) == 0U)
    {
        bool found = false;
        for (std::uint32_t i = 1U; i < m_arena.ring_size; ++i)
        {
            const std::uint32_t idx = (m_rx_head + i) % m_arena.ring_size;
            if ((m_arena.rx_descs[idx].addr & k_rx_own) != 0U)
            {
                m_rx_head = idx;
                found = true;
                break;
            }
        }
        if (!found)
        {
            ++m_recv_again;
            return hal::error::k_again;
        }
    }

    gem_bd& d = m_arena.rx_descs[m_rx_head];
    std::uint8_t* rx_buf = m_arena.rx_bufs[m_rx_head];
    const std::uint32_t status = d.status;
    const std::uint32_t pkt_len = status & k_rx_len_mask;
    const std::uint32_t wrap_bit = (m_rx_head + 1U == m_arena.ring_size) ? k_rx_wrap : 0U;
    const std::uint32_t rx_pa =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(rx_buf)) & ~k_addr_align_mask;

    if (pkt_len == 0U || ((status & k_rx_eof) == 0U))
    {
        d.status = 0U;
        if (m_env.cache != nullptr)
        {
            m_env.cache->data_sync_barrier();
        }
        d.addr = rx_pa | wrap_bit;
        if (m_env.cache != nullptr)
        {
            m_env.cache->data_sync_barrier();
        }
        m_rx_head = (m_rx_head + 1U) % m_arena.ring_size;
        const std::uint32_t rs = read_gem(k_rx_status);
        note_rx_status(rs);
        write_gem(k_rx_status, rs);
        ++m_recv_again;
        return hal::error::k_again;
    }

    const std::uint32_t copy_len = pkt_len < max_len ? pkt_len : max_len;
    if (m_env.cache != nullptr)
    {
        std::uintptr_t maint_addr = 0U;
        std::size_t maint_size = 0U;
        const auto owner = reinterpret_cast<std::uintptr_t>(rx_buf);
        if (owned_maintenance_span(owner, gem_dma_arena::k_buf_size, owner, copy_len,
                                   m_env.cache->maintenance_line_bytes(), maint_addr,
                                   maint_size) != hal::error::k_ok)
        {
            return hal::error::k_invalid;
        }
        m_env.cache->invalidate_from_device(maint_addr, maint_size);
    }
    std::memcpy(frame, rx_buf, copy_len);
    *out_len = copy_len;

    d.status = 0U;
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }
    d.addr = rx_pa | wrap_bit;
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }
    m_rx_head = (m_rx_head + 1U) % m_arena.ring_size;

    const std::uint32_t rs = read_gem(k_rx_status);
    note_rx_status(rs);
    write_gem(k_rx_status, rs);
    ++m_recv_ok;
    return hal::error::k_ok;
}

void zynq_gem::read_rx_probe(hal::gem_rx_probe& out) noexcept
{
    if (!m_ready || m_env.bus == nullptr)
    {
        out = {};
        return;
    }
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }
    const std::uint32_t rs = read_gem(k_rx_status);
    note_rx_status(rs);

    out.rx_qbar = read_gem(k_rx_qbar);
    out.rx_status = rs;
    out.rx_status_seen = m_rx_status_seen;
    out.rx_resource_errors = read_gem(k_stat_rx_res_err) & 0x3FFFFU;
    out.rx_buf_na_hits = m_rx_buf_na_hits;
    out.rx_overrun_hits = m_rx_overrun_hits;
    out.frames_rx = read_gem(k_stat_frames_rx);
    out.frames_tx = read_gem(k_stat_frames_tx);
    out.broadcast_rx = read_gem(k_stat_bcast_rx);
    out.gem_clk_ctrl = m_hooks.read_gem_clk_ctrl(*m_env.bus);
    out.rx_head = m_rx_head;
    out.ring_size = m_arena.ring_size;
    out.desc_base =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&m_arena.rx_descs[0]));
    out.recv_ok = m_recv_ok;
    out.recv_again = m_recv_again;
    out.own_mask = 0U;
    for (std::uint32_t i = 0U; i < m_arena.ring_size; ++i)
    {
        const std::uint32_t a = m_arena.rx_descs[i].addr;
        const std::uint32_t s = m_arena.rx_descs[i].status;
        if (i < k_probe_bds)
        {
            out.desc_addr[i] = a;
            out.desc_status[i] = s;
        }
        if (i < 32U && (a & k_rx_own) != 0U)
        {
            out.own_mask |= (1U << i);
        }
    }
}

} // namespace drivers
} // namespace hephaestus
