// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 GEM0 - MDIO, link events, TX/RX DMA; PHY via board gem_phy.

#include "hephaestus/hal/gem.hpp"

#include "hephaestus/hal/cache_a9.hpp"
#include "hephaestus/hal/gem_mac.hpp"
#include "hephaestus/hal/gem_phy.hpp"
#include "hephaestus/hal/irq_adapter.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_gem0 = 0xE000B000u;
constexpr std::uint32_t k_gem0_gic_id = 54u; // SPI 22

constexpr std::uint32_t k_net_ctrl = 0x000u;
constexpr std::uint32_t k_net_cfg = 0x004u;
constexpr std::uint32_t k_net_status = 0x008u;
constexpr std::uint32_t k_dma_cfg = 0x010u;
constexpr std::uint32_t k_tx_status = 0x014u;
constexpr std::uint32_t k_rx_qbar = 0x018u;
constexpr std::uint32_t k_tx_qbar = 0x01Cu;
constexpr std::uint32_t k_rx_status = 0x020u;
constexpr std::uint32_t k_ier = 0x028u;
constexpr std::uint32_t k_idr = 0x02Cu;
[[maybe_unused]] constexpr std::uint32_t k_imr = 0x030u;
constexpr std::uint32_t k_isr = 0x024u;
constexpr std::uint32_t k_phy_maint = 0x034u;
constexpr std::uint32_t k_hash_bot = 0x080u;
constexpr std::uint32_t k_hash_top = 0x084u;
constexpr std::uint32_t k_spec_addr1_bot = 0x088u;
constexpr std::uint32_t k_spec_addr1_top = 0x08Cu;
constexpr std::uint32_t k_stat_frames_tx = 0x108u;
constexpr std::uint32_t k_stat_frames_rx = 0x158u;
constexpr std::uint32_t k_stat_bcast_rx = 0x15Cu;
// UG585 register XEMACPS_RXRESERRCNT_OFFSET — frames dropped when no RX BD.
constexpr std::uint32_t k_stat_rx_res_err = 0x1A0u;

// UG585 XEMACPS_RXSR (0x020): write-1-to-clear.
constexpr std::uint32_t k_rxsr_buf_not_available = 1u << 0;
constexpr std::uint32_t k_rxsr_overrun = 1u << 2;

// SLCR GEM0 TX reference (RGMII TX_CLK). ps7_init leaves 125 MHz (1G).
constexpr std::uint32_t k_slcr_base = 0xF8000000u;
constexpr std::uint32_t k_slcr_unlock = 0x008u;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0Du;
constexpr std::uint32_t k_gem0_clk_ctrl = 0x140u;
// IO PLL ~1000 MHz: DIVISOR0=8, DIVISOR1={1,5,10} -> 125/25/2.5 MHz + CLKACT.
constexpr std::uint32_t k_gem_clk1g = (1u << 20) | (8u << 8) | 1u;   // 0x00100801
constexpr std::uint32_t k_gem_clk100 = (5u << 20) | (8u << 8) | 1u;  // 0x00500801
constexpr std::uint32_t k_gem_clk10 = (10u << 20) | (40u << 8) | 1u; // 0x00A02801
constexpr std::uint32_t k_gem_clk_mask = 0x03F03F71u;

constexpr std::uint32_t k_nc_rx_en = 1u << 2;
constexpr std::uint32_t k_nc_tx_en = 1u << 3;
constexpr std::uint32_t k_nc_mgmt_en = 1u << 4;
constexpr std::uint32_t k_nc_start_tx = 1u << 9;
constexpr std::uint32_t k_nc_clear_stats = 1u << 5;

constexpr std::uint32_t k_ns_phy_idle = 1u << 2;

// Full duplex, 100M, RX checksum offload off, FCS remove, copy all frames off.
constexpr std::uint32_t k_net_cfg_fd = 1u << 1;
constexpr std::uint32_t k_net_cfg_speed100 = 1u << 0;
constexpr std::uint32_t k_net_cfg_fcs_rem = 1u << 17;
constexpr std::uint32_t k_net_cfg_rx_buf_offset0 = 0u;
constexpr std::uint32_t k_net_cfg_clk_div48 = 3u << 18;
// Hash filters unused (empty hash tables). SpecAddr1 + broadcasts suffice.
constexpr std::uint32_t k_net_cfg_rx1536 = 1u << 8;
constexpr std::uint32_t k_net_cfg_copy_all = 1u << 4;

constexpr std::uint32_t k_pm_clause22 = 1u << 30;
constexpr std::uint32_t k_pm_write = 0x1u << 28;
constexpr std::uint32_t k_pm_read = 0x2u << 28;
constexpr std::uint32_t k_pm_must10 = 0x2u << 16;

constexpr std::uint32_t k_gem_irq_all = 0x07FFu;
[[maybe_unused]] constexpr std::uint32_t k_gem_irq_rx_complete = 1u << 1;
[[maybe_unused]] constexpr std::uint32_t k_gem_irq_tx_complete = 1u << 7;

constexpr std::uint8_t k_phy_addr_unset = 0xFFu;
constexpr std::uint8_t k_reg_bmsr = 1u;
constexpr std::uint8_t k_reg_physid1 = 2u;
constexpr std::uint8_t k_reg_physid2 = 3u;
constexpr std::uint8_t k_reg_iner = 18u;
constexpr std::uint8_t k_reg_insr = 19u;
constexpr std::uint16_t k_bmsr_link = 1u << 2;
constexpr std::uint16_t k_iner_link_change = 1u << 10;
constexpr std::uint16_t k_realtek_oui_msb = 0x001Cu;
constexpr std::uint32_t k_net_cfg_gbe = 1u << 10;

// Was 8: icmp3k (~3 frags) + background lost ~1% on both Charon and lwIP with
// complete host TX but zero reply (RX BD exhaustion / UG585 buffer_not_available).
constexpr std::uint32_t k_ring_size = 32u;
constexpr std::uint32_t k_buf_size = 1536u;
constexpr std::uint32_t k_probe_bds = 8u;

constexpr std::uint32_t k_tx_used = 1u << 31;
constexpr std::uint32_t k_tx_wrap = 1u << 30;
constexpr std::uint32_t k_tx_last = 1u << 15;
constexpr std::uint32_t k_tx_len_mask = 0x3FFFu;

constexpr std::uint32_t k_rx_wrap = 1u << 1;
constexpr std::uint32_t k_rx_own = 1u << 0; // 1 = SW owns (frame ready)
constexpr std::uint32_t k_rx_eof = 1u << 15;
[[maybe_unused]] constexpr std::uint32_t k_rx_sof = 1u << 14;
constexpr std::uint32_t k_rx_len_mask = 0x1FFFu;

// HW walks tightly packed 8-byte descriptors (cannot pad to cache lines).
// UG585: BDs must be uncached. GEM DMA is an IOP master (not SCU/ACP), so
// place BD rings in .dma_nc (Strongly-ordered 1 MiB - Xilinx xemacps 0xC02).
struct desc
{
    volatile std::uint32_t addr;
    volatile std::uint32_t status;
};

bool g_ready = false;
bool g_dma_ready = false;
bool g_link_watch = false;
std::uint8_t g_phy_addr = k_phy_addr_unset;
int g_last_link = -1;
int g_stable_candidate = -1;
std::uint8_t g_stable_count = 0;
volatile std::uint32_t g_watch_ticks = 0;
::hephaestus::hal::gem_link_change_fn g_on_link_change = nullptr;
void* g_link_arg = nullptr;

constexpr std::uint8_t k_debounce_ticks = 2u;

#define MSOS_DMA_NC __attribute__((section(".dma_nc"), aligned(32)))

// BDs must be Strongly-ordered (Xilinx 0xC02). Packet buffers stay in Normal
// DDR - unaligned memcpy to SO/Device faults on A9 and corrupts TX ARP.
MSOS_DMA_NC desc g_tx_desc[k_ring_size];
MSOS_DMA_NC desc g_rx_desc[k_ring_size];
alignas(32) std::uint8_t g_tx_buf[k_ring_size][k_buf_size];
alignas(32) std::uint8_t g_rx_buf[k_ring_size][k_buf_size];
std::uint32_t g_tx_head = 0;
std::uint32_t g_rx_head = 0;
std::uint32_t g_recv_ok = 0;
std::uint32_t g_rx_buf_na_hits = 0;
std::uint32_t g_rx_overrun_hits = 0;
std::uint32_t g_recv_again = 0;

struct live_rx
{
    volatile std::uint32_t magic;
    volatile std::uint32_t polls;
    volatile std::uint32_t recv_ok;
    volatile std::uint32_t recv_again;
    volatile std::uint32_t own_mask;
    volatile std::uint32_t max_own_mask;
    volatile std::uint32_t frames_rx;
    volatile std::uint32_t rx_status;
    volatile std::uint32_t bd0_addr;
    volatile std::uint32_t bd0_status;
    volatile std::uint32_t rx_status_seen;
    volatile std::uint32_t rx_desc_pa;
    volatile std::uint32_t rx_qbar;
    volatile std::uint32_t sctlr;
    volatile std::uint32_t mmu_desc;
    volatile std::uint32_t probe_line;
};
MSOS_DMA_NC live_rx g_live_storage;
live_rx* const g_live = &g_live_storage;

// DMA-visible addresses: QBAR and BD.addr store CPU pointer values. Valid only
// while BD/buffer VAs are identity-mapped to PA (startup/kernel L1). No IOMMU.

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void note_rx_status(std::uint32_t rs)
{
    g_live->rx_status = rs;
    g_live->rx_status_seen = g_live->rx_status_seen | rs;
    if ((rs & k_rxsr_buf_not_available) != 0u)
    {
        ++g_rx_buf_na_hits;
    }
    if ((rs & k_rxsr_overrun) != 0u)
    {
        ++g_rx_overrun_hits;
    }
}

void sample_live_rx()
{
    __asm volatile("dmb" ::: "memory");
    std::uint32_t own = 0;
    for (std::uint32_t i = 0; i < k_ring_size && i < 32u; ++i)
    {
        if ((g_rx_desc[i].addr & k_rx_own) != 0u)
        {
            own |= (1u << i);
        }
    }
    g_live->magic = 0x47334D52u; // 'RMSG'
    g_live->polls = g_live->polls + 1u;
    g_live->recv_ok = g_recv_ok;
    g_live->recv_again = g_recv_again;
    g_live->own_mask = own;
    g_live->max_own_mask = g_live->max_own_mask | own;
    // RXSR is write-1-to-clear; reading does not clear. Sticky OR for DAP.
    note_rx_status(reg(k_gem0 + k_rx_status));
    g_live->bd0_addr = g_rx_desc[0].addr;
    g_live->bd0_status = g_rx_desc[0].status;
    g_live->rx_desc_pa = reinterpret_cast<std::uint32_t>(&g_rx_desc[0]);
    g_live->rx_qbar = reg(k_gem0 + k_rx_qbar);
    g_live->frames_rx = reg(k_gem0 + k_stat_frames_rx);
    // SCTLR / ATS probes removed: GEM must not touch MMU policy registers.
    g_live->sctlr = 0;
    g_live->mmu_desc = 0;
    g_live->probe_line = 0;
}

bool wait_phy_idle(std::uint32_t spins)
{
    for (std::uint32_t i = 0; i < spins; ++i)
    {
        if ((reg(k_gem0 + k_net_status) & k_ns_phy_idle) != 0u)
        {
            return true;
        }
    }
    return false;
}

std::int32_t phy_read_raw(std::uint8_t phy_addr, std::uint8_t reg_num, std::uint16_t* val)
{
    if (!wait_phy_idle(100000u))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    reg(k_gem0 + k_phy_maint) = k_pm_clause22 | k_pm_read | k_pm_must10 |
                                (static_cast<std::uint32_t>(phy_addr) << 23) |
                                (static_cast<std::uint32_t>(reg_num) << 18);
    if (!wait_phy_idle(100000u))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    *val = static_cast<std::uint16_t>(reg(k_gem0 + k_phy_maint) & 0xFFFFu);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t phy_write_raw(std::uint8_t phy_addr, std::uint8_t reg_num, std::uint16_t val)
{
    if (!wait_phy_idle(100000u))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    reg(k_gem0 + k_phy_maint) = k_pm_clause22 | k_pm_write | k_pm_must10 |
                                (static_cast<std::uint32_t>(phy_addr) << 23) |
                                (static_cast<std::uint32_t>(reg_num) << 18) | val;
    if (!wait_phy_idle(100000u))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

void publish_link(bool up)
{
    const int v = up ? 1 : 0;
    if (v == g_last_link)
    {
        return;
    }
    g_last_link = v;
    if (g_on_link_change != nullptr)
    {
        g_on_link_change(up ? ::hephaestus::hal::gem_link_event::up
                            : ::hephaestus::hal::gem_link_event::down,
                         g_link_arg);
    }
}

void observe_link_sample(bool up)
{
    const int v = up ? 1 : 0;
    if (g_last_link < 0)
    {
        g_stable_candidate = v;
        g_stable_count = k_debounce_ticks;
        publish_link(up);
        return;
    }
    if (v == g_last_link)
    {
        g_stable_candidate = v;
        g_stable_count = 0;
        return;
    }
    if (v != g_stable_candidate)
    {
        g_stable_candidate = v;
        g_stable_count = 1;
        return;
    }
    if (g_stable_count < 0xFFu)
    {
        ++g_stable_count;
    }
    if (g_stable_count >= k_debounce_ticks)
    {
        publish_link(up);
        g_stable_count = 0;
    }
}

void link_watch_tick_body()
{
    if (!g_link_watch || !g_ready)
    {
        return;
    }
    g_watch_ticks = g_watch_ticks + 1u;
    if (g_phy_addr == k_phy_addr_unset)
    {
        return;
    }
    std::uint16_t bmsr = 0;
    if (phy_read_raw(g_phy_addr, k_reg_bmsr, &bmsr) != ::hephaestus::hal::error::k_ok)
    {
        return;
    }
    if (phy_read_raw(g_phy_addr, k_reg_bmsr, &bmsr) != ::hephaestus::hal::error::k_ok)
    {
        return;
    }
    std::uint16_t id1 = 0;
    if (phy_read_raw(g_phy_addr, k_reg_physid1, &id1) == ::hephaestus::hal::error::k_ok &&
        id1 == k_realtek_oui_msb)
    {
        std::uint16_t insr = 0;
        if (phy_read_raw(g_phy_addr, k_reg_insr, &insr) != ::hephaestus::hal::error::k_ok)
        {
            return;
        }
    }
    observe_link_sample((bmsr & k_bmsr_link) != 0u);
}

bool probe_phy_addr(std::uint8_t addr)
{
    std::uint16_t id1 = 0;
    std::uint16_t id2 = 0;
    if (phy_read_raw(addr, k_reg_physid1, &id1) != ::hephaestus::hal::error::k_ok)
    {
        return false;
    }
    if (phy_read_raw(addr, k_reg_physid2, &id2) != ::hephaestus::hal::error::k_ok)
    {
        return false;
    }
    if (id1 == 0u || id1 == 0xFFFFu || id2 == 0u || id2 == 0xFFFFu)
    {
        return false;
    }
    g_phy_addr = addr;
    return true;
}

// RGMII TX_CLK comes from SLCR.GEM0_CLK_CTRL; RX_CLK comes from the PHY.
// Leaving Linux/ps7 125 MHz while the PHY is forced to 100M makes TX ARP
// replies leave FramesTxedOk but appear garbled (or invisible) on the wire.
void apply_gem_tx_ref_clk(std::uint16_t speed_code)
{
    std::uint32_t clk = k_gem_clk100;
    if (speed_code == 2u)
    {
        clk = k_gem_clk1g;
    }
    else if (speed_code == 0u)
    {
        clk = k_gem_clk10;
    }

    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    const std::uint32_t cur = reg(k_slcr_base + k_gem0_clk_ctrl);
    reg(k_slcr_base + k_gem0_clk_ctrl) = (cur & ~k_gem_clk_mask) | (clk & k_gem_clk_mask);
    __asm volatile("dsb" ::: "memory");
}

void apply_mac_speed_from_phy()
{
    if (g_phy_addr == k_phy_addr_unset)
    {
        return;
    }

    std::uint32_t cfg = k_net_cfg_fcs_rem | k_net_cfg_clk_div48 | k_net_cfg_rx_buf_offset0 |
                        k_net_cfg_rx1536 | k_net_cfg_copy_all;

    // SpecAddr1 + broadcast; do not enable hash with leftover Linux tables.
    reg(k_gem0 + k_hash_bot) = 0u;
    reg(k_gem0 + k_hash_top) = 0u;

    std::uint16_t speed_code = 1u; // 100M (board prefer100 default)
    bool full_duplex = true;
    if (!::hephaestus::hal::gem_phy_read_speed_duplex(g_phy_addr, &speed_code, &full_duplex))
    {
        speed_code = 1u;
        full_duplex = true;
    }
    if (full_duplex)
    {
        cfg |= k_net_cfg_fd;
    }
    if (speed_code == 2u)
    {
        cfg |= k_net_cfg_gbe;
    }
    else if (speed_code == 1u)
    {
        cfg |= k_net_cfg_speed100;
    }

    apply_gem_tx_ref_clk(speed_code);
    reg(k_gem0 + k_net_cfg) = cfg;
}

void init_dma_rings()
{
    // Env (startup.s + mpuInit) maps .dma_nc Strongly-ordered before GEM runs.
    // .dma_nc is already zeroed at boot; re-init descriptors for GEM.
    for (std::uint32_t i = 0; i < k_ring_size; ++i)
    {
        g_tx_desc[i].addr = reinterpret_cast<std::uint32_t>(&g_tx_buf[i][0]);
        g_tx_desc[i].status = k_tx_used;
        if (i + 1u == k_ring_size)
        {
            g_tx_desc[i].status |= k_tx_wrap;
        }

        g_rx_desc[i].addr = reinterpret_cast<std::uint32_t>(&g_rx_buf[i][0]) & ~0x3u;
        if (i + 1u == k_ring_size)
        {
            g_rx_desc[i].addr |= k_rx_wrap;
        }
        // OWN=0: hardware owns empty buffer.
        g_rx_desc[i].status = 0;
    }
    __asm volatile("dsb" ::: "memory");

    g_tx_head = 0;
    g_rx_head = 0;
    g_recv_ok = 0;
    g_recv_again = 0;
    g_live->magic = 0x47334D52u;
    g_live->polls = 0;
    g_live->recv_ok = 0;
    g_live->recv_again = 0;
    g_live->own_mask = 0;
    g_live->max_own_mask = 0;
    g_live->frames_rx = 0;
    g_live->rx_status = 0;
    g_live->bd0_addr = 0;
    g_live->bd0_status = 0;
    g_live->rx_status_seen = 0;
    g_live->rx_desc_pa = reinterpret_cast<std::uint32_t>(&g_rx_desc[0]);
    g_live->rx_qbar = 0;
    g_live->sctlr = 0;
    g_live->mmu_desc = 0;
    g_live->probe_line = 0;
}

void enable_mac_dma()
{
    if (g_dma_ready)
    {
        return;
    }

    init_dma_rings();

    // Disable RX/TX while programming queues.
    std::uint32_t nc = reg(k_gem0 + k_net_ctrl);
    nc &= ~(k_nc_rx_en | k_nc_tx_en);
    reg(k_gem0 + k_net_ctrl) = nc | k_nc_mgmt_en;

    apply_mac_speed_from_phy();

    // RX buf size 1536/64=24; TX/RX pbuf 4KB; INCR16 one-hot AHB burst.
    reg(k_gem0 + k_dma_cfg) = (24u << 16) | (1u << 10) | (3u << 8) | 0x10u;

    reg(k_gem0 + k_rx_qbar) = reinterpret_cast<std::uint32_t>(&g_rx_desc[0]);
    reg(k_gem0 + k_tx_qbar) = reinterpret_cast<std::uint32_t>(&g_tx_desc[0]);

    reg(k_gem0 + k_rx_status) = 0xFu;
    reg(k_gem0 + k_tx_status) = 0xFFu;

    nc = k_nc_mgmt_en | k_nc_clear_stats | k_nc_rx_en | k_nc_tx_en;
    reg(k_gem0 + k_net_ctrl) = nc;

    g_dma_ready = true;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── init ─────────────────────────────────────────────────────
std::int32_t gem_init(std::uint8_t instance)
{
    if (instance != 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    reg(k_gem0 + k_net_ctrl) = k_nc_mgmt_en;
    reg(k_gem0 + k_net_cfg) = k_net_cfg_clk_div48;
    reg(k_gem0 + k_spec_addr1_bot) = gem_mac_bot();
    reg(k_gem0 + k_spec_addr1_top) = gem_mac_top();

    reg(k_gem0 + k_idr) = k_gem_irq_all;
    [[maybe_unused]] volatile std::uint32_t isr_clr = reg(k_gem0 + k_isr);

    g_ready = true;
    g_dma_ready = false;
    g_last_link = -1;
    g_phy_addr = k_phy_addr_unset;
    static constexpr std::uint8_t k_probe_order[] = {1u, 0u, 2u, 3u, 4u, 5u, 6u, 7u};
    for (std::uint8_t a : k_probe_order)
    {
        if (probe_phy_addr(a))
        {
            break;
        }
    }

    if (g_phy_addr != k_phy_addr_unset)
    {
        gem_phy_prefer100(g_phy_addr);
    }
    enable_mac_dma();
    return ::hephaestus::hal::error::k_ok;
}

std::uint8_t gem_phy_addr()
{
    return g_phy_addr;
}

// ── phy ──────────────────────────────────────────────────────
std::int32_t gem_phy_read(std::uint8_t phy_addr, std::uint8_t reg_num, std::uint16_t* val)
{
    if (!g_ready || val == nullptr || phy_addr > 31u || reg_num > 31u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::int32_t rc = phy_read_raw(phy_addr, reg_num, val);
    if (rc != ::hephaestus::hal::error::k_ok)
    {
        return rc;
    }
    if (*val == 0xFFFFu || *val == 0x0000u)
    {
        return ::hephaestus::hal::error::k_io;
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t gem_phy_write(std::uint8_t phy_addr, std::uint8_t reg_num, std::uint16_t val)
{
    if (!g_ready || phy_addr > 31u || reg_num > 31u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return phy_write_raw(phy_addr, reg_num, val);
}

// ── link ─────────────────────────────────────────────────────
bool gem_link_up(std::uint8_t instance)
{
    if (!g_ready || instance != 0u || g_phy_addr == k_phy_addr_unset)
    {
        return false;
    }
    std::uint16_t bmsr = 0;
    if (phy_read_raw(g_phy_addr, k_reg_bmsr, &bmsr) != ::hephaestus::hal::error::k_ok)
    {
        return false;
    }
    if (phy_read_raw(g_phy_addr, k_reg_bmsr, &bmsr) != ::hephaestus::hal::error::k_ok)
    {
        return false;
    }
    return (bmsr & k_bmsr_link) != 0u;
}

void gem_get_mac(std::uint8_t out[6])
{
    if (out == nullptr)
    {
        return;
    }
    const std::uint32_t bot = gem_mac_bot();
    const std::uint32_t top = gem_mac_top();
    out[0] = static_cast<std::uint8_t>(bot & 0xFFu);
    out[1] = static_cast<std::uint8_t>((bot >> 8) & 0xFFu);
    out[2] = static_cast<std::uint8_t>((bot >> 16) & 0xFFu);
    out[3] = static_cast<std::uint8_t>((bot >> 24) & 0xFFu);
    out[4] = static_cast<std::uint8_t>(top & 0xFFu);
    out[5] = static_cast<std::uint8_t>((top >> 8) & 0xFFu);
}

void gem_link_interrupt_enable(gem_link_change_fn on_link_change, void* arg)
{
    g_on_link_change = on_link_change;
    g_link_arg = arg;
    g_link_watch = true;
    g_last_link = -1;
    g_stable_candidate = -1;
    g_stable_count = 0;

    if (g_phy_addr != k_phy_addr_unset)
    {
        std::uint16_t id1 = 0;
        if (phy_read_raw(g_phy_addr, k_reg_physid1, &id1) == ::hephaestus::hal::error::k_ok &&
            id1 == k_realtek_oui_msb)
        {
            if (phy_write_raw(g_phy_addr, k_reg_iner, k_iner_link_change) != ::hephaestus::hal::error::k_ok)
            {
                // Link-change interrupts stay masked. The timer poll still samples BMSR.
            }
        }
    }

    reg(k_gem0 + k_ier) = k_gem_irq_all;
    ::hephaestus::hal::irq_adapter_line_enable(k_gem0_gic_id, 0xA0u);

    // Immediate sample; env must continue calling gem_link_poll() ~every 50 ms.
    link_watch_tick_body();
}

void gem_link_interrupt_disable()
{
    g_link_watch = false;
    g_on_link_change = nullptr;
    g_link_arg = nullptr;
    reg(k_gem0 + k_idr) = k_gem_irq_all;
    ::hephaestus::hal::irq_adapter_line_disable(k_gem0_gic_id);
    if (g_phy_addr != k_phy_addr_unset)
    {
        std::uint16_t id1 = 0;
        if (phy_read_raw(g_phy_addr, k_reg_physid1, &id1) == ::hephaestus::hal::error::k_ok &&
            id1 == k_realtek_oui_msb)
        {
            if (phy_write_raw(g_phy_addr, k_reg_iner, 0) != ::hephaestus::hal::error::k_ok)
            {
                // The PHY interrupt mask was left set. The GEM interrupt is already disabled.
            }
        }
    }
}

void gem_link_poll()
{
    link_watch_tick_body();
}

std::uint32_t gem_link_watch_ticks()
{
    return g_watch_ticks;
}

// ── isr ──────────────────────────────────────────────────────
bool gem_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    if (gic_id != k_gem0_gic_id || !g_ready)
    {
        return false;
    }
    // UG585: clear gem.intr_status bits by writing 1 in the handler.
    const std::uint32_t isr = reg(k_gem0 + k_isr);
    if (isr == 0u)
    {
        return false;
    }
    reg(k_gem0 + k_isr) = isr;
    return true;
}

// ── frames ───────────────────────────────────────────────────
std::int32_t gem_send_raw(std::uint8_t instance, const void* frame, std::uint32_t len)
{
    if (!g_ready || instance != 0u || frame == nullptr || len < 14u || len > k_buf_size)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    enable_mac_dma();

    // Fragmented ICMP/IP TX needs several BDs back-to-back; brief spin if the
    // MAC still owns the next descriptor (maps to mid-datagram drop otherwise).
    desc* d = &g_tx_desc[g_tx_head];
    for (std::uint32_t spin = 0; (d->status & k_tx_used) == 0u; ++spin)
    {
        if (spin >= 10000u)
        {
            return ::hephaestus::hal::error::k_busy;
        }
        __asm volatile("yield" ::: "memory");
        d = &g_tx_desc[g_tx_head];
    }

    std::memcpy(g_tx_buf[g_tx_head], frame, len);
    ::hephaestus::hal::cache_clean_data(reinterpret_cast<std::uint32_t>(&g_tx_buf[g_tx_head][0]),
                                     len);

    std::uint32_t status = (len & k_tx_len_mask) | k_tx_last;
    if (g_tx_head + 1u == k_ring_size)
    {
        status |= k_tx_wrap;
    }
    d->addr = reinterpret_cast<std::uint32_t>(&g_tx_buf[g_tx_head][0]);
    // SO BD: status last so MAC sees complete descriptor.
    __asm volatile("dsb" ::: "memory");
    d->status = status;
    __asm volatile("dsb" ::: "memory");

    g_tx_head = (g_tx_head + 1u) % k_ring_size;

    reg(k_gem0 + k_net_ctrl) = reg(k_gem0 + k_net_ctrl) | k_nc_start_tx;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t gem_recv_raw(std::uint8_t instance, void* frame, std::uint32_t max_len,
                          std::uint32_t* out_len)
{
    if (!g_ready || instance != 0u || frame == nullptr || out_len == nullptr || max_len == 0u)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    enable_mac_dma();

    // Light poll: one BD head load only (no ring-wide SO hammering).
    if ((g_live->polls & 0x3Fu) == 0u)
    {
        sample_live_rx();
    }
    else
    {
        g_live->polls = g_live->polls + 1u;
    }

    __asm volatile("dmb" ::: "memory");
    if ((g_rx_desc[g_rx_head].addr & k_rx_own) == 0u)
    {
        bool found = false;
        for (std::uint32_t i = 1; i < k_ring_size; ++i)
        {
            const std::uint32_t idx = (g_rx_head + i) % k_ring_size;
            if ((g_rx_desc[idx].addr & k_rx_own) != 0u)
            {
                g_rx_head = idx;
                found = true;
                break;
            }
        }
        if (!found)
        {
            ++g_recv_again;
            return ::hephaestus::hal::error::k_again;
        }
    }

    desc& d = g_rx_desc[g_rx_head];
    const std::uint32_t status = d.status;
    const std::uint32_t pkt_len = status & k_rx_len_mask;
    const std::uint32_t wrap_bit = (g_rx_head + 1u == k_ring_size) ? k_rx_wrap : 0u;
    if (pkt_len == 0u || ((status & k_rx_eof) == 0u))
    {
        d.status = 0;
        __asm volatile("dsb" ::: "memory");
        d.addr = (reinterpret_cast<std::uint32_t>(&g_rx_buf[g_rx_head][0]) & ~0x3u) | wrap_bit;
        __asm volatile("dsb" ::: "memory");
        g_rx_head = (g_rx_head + 1u) % k_ring_size;
        const std::uint32_t rs = reg(k_gem0 + k_rx_status);
        note_rx_status(rs);
        reg(k_gem0 + k_rx_status) = rs;
        ++g_recv_again;
        return ::hephaestus::hal::error::k_again;
    }

    const std::uint32_t copy_len = pkt_len < max_len ? pkt_len : max_len;
    ::hephaestus::hal::cache_invalidate_data(reinterpret_cast<std::uint32_t>(&g_rx_buf[g_rx_head][0]),
                                          copy_len);
    std::memcpy(frame, g_rx_buf[g_rx_head], copy_len);
    *out_len = copy_len;

    // Clear OWN last: write buffer addr with OWN=0 (bit0 clear).
    d.status = 0;
    __asm volatile("dsb" ::: "memory");
    d.addr = (reinterpret_cast<std::uint32_t>(&g_rx_buf[g_rx_head][0]) & ~0x3u) | wrap_bit;
    __asm volatile("dsb" ::: "memory");
    g_rx_head = (g_rx_head + 1u) % k_ring_size;
    const std::uint32_t rs = reg(k_gem0 + k_rx_status);
    note_rx_status(rs);
    reg(k_gem0 + k_rx_status) = rs;

    ++g_recv_ok;
    return ::hephaestus::hal::error::k_ok;
}

void read_gem_rx_probe(gem_rx_probe* out)
{
    if (out == nullptr)
    {
        return;
    }
    __asm volatile("dsb" ::: "memory");
    out->rx_qbar = reg(k_gem0 + k_rx_qbar);
    out->rx_status = reg(k_gem0 + k_rx_status);
    out->rx_status_seen = g_live->rx_status_seen;
    out->rx_resource_errors = reg(k_gem0 + k_stat_rx_res_err) & 0x3FFFFu;
    out->rx_buf_na_hits = g_rx_buf_na_hits;
    out->rx_overrun_hits = g_rx_overrun_hits;
    out->frames_rx = reg(k_gem0 + k_stat_frames_rx);
    out->frames_tx = reg(k_gem0 + k_stat_frames_tx);
    out->broadcast_rx = reg(k_gem0 + k_stat_bcast_rx);
    out->gem_clk_ctrl = reg(k_slcr_base + k_gem0_clk_ctrl);
    out->rx_head = g_rx_head;
    out->ring_size = k_ring_size;
    out->desc_base = reinterpret_cast<std::uint32_t>(&g_rx_desc[0]);
    out->recv_ok = g_recv_ok;
    out->recv_again = g_recv_again;
    out->own_mask = 0;
    for (std::uint32_t i = 0; i < k_ring_size; ++i)
    {
        const std::uint32_t a = g_rx_desc[i].addr;
        const std::uint32_t s = g_rx_desc[i].status;
        if (i < k_probe_bds)
        {
            out->desc_addr[i] = a;
            out->desc_status[i] = s;
        }
        if (i < 32u && (a & k_rx_own) != 0u)
        {
            out->own_mask |= (1u << i);
        }
    }
}
} // namespace hal
} // namespace hephaestus
