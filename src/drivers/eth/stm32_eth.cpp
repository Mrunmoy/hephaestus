// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/eth_driver.hpp"
#include "hephaestus/drivers/stm32f746_memory.hpp"

#include <cstring>
#include <utility>

namespace hephaestus::drivers
{
namespace
{
// ── MAC registers (RM0385 §38.8.1) ───────────────────────────
constexpr std::uint32_t k_maccr = 0x0000U;
constexpr std::uint32_t k_macffr = 0x0004U;
constexpr std::uint32_t k_macmiiar = 0x0010U;
constexpr std::uint32_t k_macmiidr = 0x0014U;
constexpr std::uint32_t k_macfcr = 0x0018U;
constexpr std::uint32_t k_maca0hr = 0x0040U;
constexpr std::uint32_t k_maca0lr = 0x0044U;
// ── MMC registers (RM0385 §38.8.2) ───────────────────────────
constexpr std::uint32_t k_mmcrimr = 0x010CU;
constexpr std::uint32_t k_mmctimr = 0x0110U;
// ── DMA registers (RM0385 §38.8.4) ───────────────────────────
constexpr std::uint32_t k_dmabmr = 0x1000U;
constexpr std::uint32_t k_dmatpdr = 0x1004U;
constexpr std::uint32_t k_dmarpdr = 0x1008U;
constexpr std::uint32_t k_dmardlar = 0x100CU;
constexpr std::uint32_t k_dmatdlar = 0x1010U;
constexpr std::uint32_t k_dmasr = 0x1014U;
constexpr std::uint32_t k_dmaomr = 0x1018U;
constexpr std::uint32_t k_dmaier = 0x101CU;
// ── SYSCFG (RM0385 §7.2.2) ───────────────────────────────────
constexpr std::uint32_t k_syscfg_pmc = 0x04U;
constexpr std::uint32_t k_pmc_rmii = 1U << 23U;

constexpr std::uint32_t k_maccr_re = 1U << 2U;
constexpr std::uint32_t k_maccr_te = 1U << 3U;
constexpr std::uint32_t k_maccr_rd = 1U << 9U;
constexpr std::uint32_t k_maccr_dm = 1U << 11U;
constexpr std::uint32_t k_maccr_fes = 1U << 14U;

constexpr std::uint32_t k_macffr_pm = 1U << 0U;
constexpr std::uint32_t k_macffr_pam = 1U << 4U;

constexpr std::uint32_t k_miiar_mb = 1U << 0U;
constexpr std::uint32_t k_miiar_mw = 1U << 1U;
constexpr std::uint32_t k_miiar_cr_shift = 2U;
constexpr std::uint32_t k_miiar_mr_shift = 6U;
constexpr std::uint32_t k_miiar_pa_shift = 11U;

constexpr std::uint32_t k_maca0hr_mo = 1U << 31U;

// RGUFM | RFAEM | RFCEM and TGFM | TGFMSCM | TGFSCM: the MMC counters keep counting, but their
// half-full interrupts are masked so they cannot hold the ETH IRQ asserted (RM0385 §38.8.2).
constexpr std::uint32_t k_mmcrimr_mask = (1U << 17U) | (1U << 6U) | (1U << 5U);
constexpr std::uint32_t k_mmctimr_mask = (1U << 21U) | (1U << 15U) | (1U << 14U);

constexpr std::uint32_t k_dmabmr_sr = 1U << 0U;
constexpr std::uint32_t k_dmabmr_dsl_4_words = 4U << 2U;
constexpr std::uint32_t k_dmabmr_pbl_32 = 32U << 8U;
constexpr std::uint32_t k_dmabmr_rdp_32 = 32U << 17U;
constexpr std::uint32_t k_dmabmr_usp = 1U << 23U;
constexpr std::uint32_t k_dmabmr_aab = 1U << 25U;

constexpr std::uint32_t k_dmaomr_sr = 1U << 1U;
constexpr std::uint32_t k_dmaomr_osf = 1U << 2U;
constexpr std::uint32_t k_dmaomr_st = 1U << 13U;
constexpr std::uint32_t k_dmaomr_tsf = 1U << 21U;
constexpr std::uint32_t k_dmaomr_rsf = 1U << 25U;

constexpr std::uint32_t k_dmasr_tbus = 1U << 2U;
constexpr std::uint32_t k_dmasr_ros = 1U << 4U;
constexpr std::uint32_t k_dmasr_tus = 1U << 5U;
constexpr std::uint32_t k_dmasr_rs = 1U << 6U;
constexpr std::uint32_t k_dmasr_rbus = 1U << 7U;
constexpr std::uint32_t k_dmasr_fbes = 1U << 13U;
constexpr std::uint32_t k_dmasr_w1c_mask = 0x0001E7FFU; // Bits 16:0 except reserved 12:11.
constexpr std::uint32_t k_dmasr_rps_mask = 0x7U << 17U;
constexpr std::uint32_t k_dmasr_tps_mask = 0x7U << 20U;

constexpr std::uint32_t k_dmaier_rie = 1U << 6U;
constexpr std::uint32_t k_dmaier_rbuie = 1U << 7U;
constexpr std::uint32_t k_dmaier_roie = 1U << 4U;
constexpr std::uint32_t k_dmaier_tuie = 1U << 5U;
constexpr std::uint32_t k_dmaier_fbeie = 1U << 13U;
constexpr std::uint32_t k_dmaier_aise = 1U << 15U;
constexpr std::uint32_t k_dmaier_nise = 1U << 16U;

// ── Descriptor bits (RM0385 §38.6.7, §38.6.8) ────────────────
constexpr std::uint32_t k_des0_own = 1U << 31U;
constexpr std::uint32_t k_tdes0_ls = 1U << 29U;
constexpr std::uint32_t k_tdes0_fs = 1U << 28U;
constexpr std::uint32_t k_tdes0_cic_full = 3U << 22U;
constexpr std::uint32_t k_tdes0_ter = 1U << 21U;
constexpr std::uint32_t k_tdes0_es = 1U << 15U;
constexpr std::uint32_t k_tdes1_tbs1_mask = 0x1FFFU;

constexpr std::uint32_t k_rdes0_fl_shift = 16U;
constexpr std::uint32_t k_rdes0_fl_mask = 0x3FFFU;
constexpr std::uint32_t k_rdes0_es = 1U << 15U;
constexpr std::uint32_t k_rdes0_fs = 1U << 9U;
constexpr std::uint32_t k_rdes0_ls = 1U << 8U;
constexpr std::uint32_t k_rdes1_rer = 1U << 15U;

constexpr std::size_t k_fcs_bytes = 4U;
constexpr std::size_t k_cache_line = 32U;

void saturating_inc(std::uint32_t& counter) noexcept
{
    if (counter != 0xFFFFFFFFU)
    {
        ++counter;
    }
}

[[nodiscard]] std::uint32_t dma_address(const volatile void* p) noexcept
{
    // The Ethernet DMA has a 32-bit address bus; host simulation truncates, which tests accept
    // because the simulated DMA works from ring indices.
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
}

[[nodiscard]] bool f746_eth_reachable(std::uintptr_t addr, std::size_t size) noexcept
{
    return stm32f746_dma_reachable(stm32f7_bus_master::eth_dma, addr, size, true);
}

} // namespace

// RM0385 §2.2.2 (ETH at 0x40028000, SYSCFG at 0x40013800), Table 46 (ETH global IRQ 61).
const stm32_eth_descriptor k_stm32f746_eth_desc{
    0x40028000U,
    0x40013800U,
    61U,
    0x80U,
    make_clock_token(clock_domain_id::eth, 0U),
    make_clock_token(clock_domain_id::eth, 1U),
    make_clock_token(clock_domain_id::eth, 2U),
    make_clock_token(clock_domain_id::syscfg),
    100000U,
    10000U,
    20000U,
    1000000U,
    2U,
    &f746_eth_reachable,
};

stm32_eth::stm32_eth(const stm32_eth_descriptor& desc, core::environment& env,
                     stm32_eth_arena arena, core::ownership_registry* ownership,
                     std::size_t lease_slot, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(env)
    , m_arena(arena)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

bool stm32_eth::env_ok() const noexcept
{
    return m_env.is_complete();
}

std::int32_t stm32_eth::validate_arena() const noexcept
{
    const stm32_eth_arena& a = m_arena;
    if (a.tx_descs == nullptr || a.rx_descs == nullptr || a.tx_bufs == nullptr ||
        a.rx_bufs == nullptr || a.tx_count < 2U || a.rx_count < 2U ||
        a.tx_count > k_stm32_eth_max_ring || a.rx_count > k_stm32_eth_max_ring)
    {
        return hal::error::k_invalid;
    }
    const std::array<std::pair<std::uintptr_t, std::size_t>, 4U> spans{{
        {reinterpret_cast<std::uintptr_t>(a.tx_descs), a.tx_count * sizeof(stm32_eth_dma_desc)},
        {reinterpret_cast<std::uintptr_t>(a.rx_descs), a.rx_count * sizeof(stm32_eth_dma_desc)},
        {reinterpret_cast<std::uintptr_t>(a.tx_bufs), a.tx_count * k_stm32_eth_buffer_bytes},
        {reinterpret_cast<std::uintptr_t>(a.rx_bufs), a.rx_count * k_stm32_eth_buffer_bytes},
    }};
    for (const auto& span : spans)
    {
        if ((span.first % k_cache_line) != 0U)
        {
            return hal::error::k_invalid;
        }
        if (m_desc->dma_reachable != nullptr && !m_desc->dma_reachable(span.first, span.second))
        {
            return hal::error::k_invalid;
        }
    }
    return hal::error::k_ok;
}

void stm32_eth::write_settled(std::uint32_t offset, std::uint32_t value) noexcept
{
    // ES0290 §2.14.5 workaround: wait four TX/RX clocks after a write before the next one.
    m_env.bus->write32(m_desc->base, offset, value);
    m_env.bus->read_discard32(m_desc->base, offset);
    m_env.clock->delay_us(m_desc->settle_us);
}

void stm32_eth::clean(const volatile void* addr, std::size_t size) noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(reinterpret_cast<std::uintptr_t>(addr), size);
    }
}

void stm32_eth::dmb() noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_memory_barrier();
    }
}

void stm32_eth::dsb() noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->data_sync_barrier();
    }
}

void stm32_eth::invalidate(const volatile void* addr, std::size_t size) noexcept
{
    if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(addr), size);
    }
}

std::uint32_t stm32_eth::mdio_clock_range() const noexcept
{
    // RM0385 §38.8.1 ETH_MACMIIAR.CR: keep MDC at or below 2.5 MHz.
    const std::uint32_t hclk = m_env.clocks->peripheral_clock_hz(m_desc->mac_clock_token);
    if (hclk >= 150000000U)
    {
        return 4U; // HCLK/102
    }
    if (hclk >= 100000000U)
    {
        return 1U; // HCLK/62
    }
    if (hclk >= 60000000U)
    {
        return 0U; // HCLK/42
    }
    if (hclk >= 35000000U)
    {
        return 3U; // HCLK/26
    }
    return 2U; // HCLK/16
}

std::uint32_t stm32_eth::maccr_link_bits() const noexcept
{
    std::uint32_t bits = 0U;
    bits |= m_link.speed_100 ? k_maccr_fes : 0U;
    // Half duplex keeps retries enabled (RD = 0); full duplex has no collisions to retry.
    bits |= m_link.full_duplex ? (k_maccr_dm | k_maccr_rd) : 0U;
    return bits;
}

std::int32_t stm32_eth::release_clocks() noexcept
{
    // Release in reverse order and keep going after a failure, so every clock that can be gated
    // is gated. The first failure is returned and every failure is counted.
    const std::array<std::uint32_t, 4U> tokens{m_desc->rx_clock_token, m_desc->tx_clock_token,
                                               m_desc->mac_clock_token, m_desc->syscfg_clock_token};
    std::int32_t first_rc = hal::error::k_ok;
    for (const std::uint32_t token : tokens)
    {
        const std::int32_t rc = m_env.clocks->disable_peripheral(token);
        if (rc != hal::error::k_ok)
        {
            saturating_inc(m_stats.clock_release_failures);
            first_rc = (first_rc == hal::error::k_ok) ? rc : first_rc;
        }
    }
    return first_rc;
}

std::size_t stm32_eth::whole_lines(std::size_t length) const noexcept
{
    // By-address maintenance works on whole lines and refuses partial ones (cortex_m7_dcache_ops
    // returns k_invalid and does nothing). Every TX/RX buffer is exclusive to its descriptor and
    // a whole number of lines long, so widening to the buffer's lines is safe.
    const std::size_t line = (m_env.cache != nullptr) ? m_env.cache->maintenance_line_bytes() : 1U;
    const std::size_t rounded = ((length + line - 1U) / line) * line;
    return (rounded <= k_stm32_eth_buffer_bytes) ? rounded : k_stm32_eth_buffer_bytes;
}

std::int32_t stm32_eth::init(const stm32_eth_config& config) noexcept
{
    if (!env_ok() || m_desc == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (m_env.domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    if (m_initialized)
    {
        return hal::error::k_busy;
    }
    if (config.rx_checksum_offload)
    {
        // RM0385 §38.8.4 DMABMR.EDFE: IPv4 checksum offload (MACCR.IPCO) needs the enhanced
        // 8-word descriptor format. This driver uses the normal 4-word format, so it refuses.
        return hal::error::k_no_sys;
    }
    const std::int32_t arena_rc = validate_arena();
    if (arena_rc != hal::error::k_ok)
    {
        return arena_rc;
    }
    if (m_ownership != nullptr)
    {
        const std::int32_t lease_rc = m_ownership->acquire(m_lease_slot, m_owner_id, m_env.domain);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
        m_leased = true;
    }
    m_config = config;
    m_stats = stm32_eth_stats{};
    m_faulted = false;
    m_env.bus->clear_bus_fault();

    auto fail = [this](std::int32_t rc) noexcept
    {
        // The original error is the one the caller needs; a release failure during the unwind
        // is still counted in stats().clock_release_failures.
        const std::int32_t release_rc = release_clocks();
        if (m_leased && m_ownership != nullptr &&
            m_ownership->release(m_lease_slot, m_owner_id) == hal::error::k_ok)
        {
            m_leased = false;
        }
        return (rc != hal::error::k_ok) ? rc : release_rc;
    };

    // RM0385 §38.4.4: select MII/RMII before the MAC clocks are enabled.
    const std::int32_t sys_rc = m_env.clocks->enable_peripheral(m_desc->syscfg_clock_token);
    if (sys_rc != hal::error::k_ok)
    {
        return fail(sys_rc);
    }
    if (config.interface == stm32_eth_interface::rmii)
    {
        m_env.bus->set_bits32(m_desc->syscfg_base, k_syscfg_pmc, k_pmc_rmii);
    }
    else
    {
        m_env.bus->clear_bits32(m_desc->syscfg_base, k_syscfg_pmc, k_pmc_rmii);
    }
    m_env.bus->read_discard32(m_desc->syscfg_base, k_syscfg_pmc);

    const std::array<std::uint32_t, 3U> tokens{m_desc->mac_clock_token, m_desc->tx_clock_token,
                                               m_desc->rx_clock_token};
    for (const std::uint32_t token : tokens)
    {
        const std::int32_t clk_rc = m_env.clocks->enable_peripheral(token);
        if (clk_rc != hal::error::k_ok)
        {
            return fail(clk_rc);
        }
    }

    // RM0385 §38.8.4 DMABMR.SR resets MAC and DMA; it completes only once every PHY clock runs.
    m_env.bus->set_bits32(m_desc->base, k_dmabmr, k_dmabmr_sr);
    const std::int32_t reset_rc =
        core::wait_register_bits(*m_env.bus, m_desc->base, k_dmabmr, k_dmabmr_sr, 0U, *m_env.clock,
                                 m_desc->reset_timeout_us, m_desc->max_polls);
    if (reset_rc != hal::error::k_ok)
    {
        return fail(reset_rc);
    }

    m_env.bus->write32(m_desc->base, k_macmiiar, mdio_clock_range() << k_miiar_cr_shift);

    // Address 0 high/low (RM0385 §38.8.1). The low register write latches the pair.
    write_settled(k_maca0hr,
                  k_maca0hr_mo | (static_cast<std::uint32_t>(config.mac[5]) << 8U) | config.mac[4]);
    write_settled(k_maca0lr, (static_cast<std::uint32_t>(config.mac[3]) << 24U) |
                                 (static_cast<std::uint32_t>(config.mac[2]) << 16U) |
                                 (static_cast<std::uint32_t>(config.mac[1]) << 8U) | config.mac[0]);
    write_settled(k_macffr, (config.promiscuous ? k_macffr_pm : 0U) |
                                (config.pass_all_multicast ? k_macffr_pam : 0U));
    write_settled(k_macfcr, 0U);
    write_settled(k_maccr, maccr_link_bits());
    m_env.bus->write32(m_desc->base, k_mmcrimr, k_mmcrimr_mask);
    m_env.bus->write32(m_desc->base, k_mmctimr, k_mmctimr_mask);

    write_settled(k_dmabmr, k_dmabmr_aab | k_dmabmr_usp | k_dmabmr_rdp_32 | k_dmabmr_pbl_32 |
                                k_dmabmr_dsl_4_words);
    // ES0290 §2.14.4: transmit store-and-forward is mandatory. ES0290 §2.14.3: never flush the
    // TxFIFO, so DMAOMR.FTF is not used anywhere in this driver.
    write_settled(k_dmaomr, k_dmaomr_tsf | k_dmaomr_rsf | k_dmaomr_osf);

    setup_rings();
    m_env.bus->write32(m_desc->base, k_dmatdlar, dma_address(&m_arena.tx_descs[0]));
    m_env.bus->write32(m_desc->base, k_dmardlar, dma_address(&m_arena.rx_descs[0]));

    m_env.bus->write32(m_desc->base, k_dmasr, k_dmasr_w1c_mask);
    m_env.bus->write32(m_desc->base, k_dmaier,
                       k_dmaier_nise | k_dmaier_aise | k_dmaier_rie | k_dmaier_rbuie |
                           k_dmaier_roie | k_dmaier_tuie | k_dmaier_fbeie);

    if (m_env.bus->had_bus_fault())
    {
        return fail(hal::error::k_io);
    }
    m_initialized = true;
    return hal::error::k_ok;
}

void stm32_eth::setup_rings() noexcept
{
    for (std::uint32_t i = 0U; i < m_arena.tx_count; ++i)
    {
        stm32_eth_dma_desc& d = m_arena.tx_descs[i];
        d.des0 = (i + 1U == m_arena.tx_count) ? k_tdes0_ter : 0U;
        d.des1 = 0U;
        d.des2 = dma_address(&m_arena.tx_bufs[i][0]);
        d.des3 = 0U;
        clean(&d, sizeof(d));
        m_tx_in_flight[i] = false;
    }
    for (std::uint32_t i = 0U; i < m_arena.rx_count; ++i)
    {
        stm32_eth_dma_desc& d = m_arena.rx_descs[i];
        d.des1 = static_cast<std::uint32_t>(k_stm32_eth_buffer_bytes) |
                 ((i + 1U == m_arena.rx_count) ? k_rdes1_rer : 0U);
        d.des2 = dma_address(&m_arena.rx_bufs[i][0]);
        d.des3 = 0U;
        // Drop any dirty lines over the buffer before the DMA owns it.
        invalidate(&m_arena.rx_bufs[i][0], k_stm32_eth_buffer_bytes);
        d.des0 = k_des0_own;
        clean(&d, sizeof(d));
    }
    m_tx_head = 0U;
    m_tx_tail = 0U;
    m_rx_head = 0U;
    dsb();
}

std::int32_t stm32_eth::start() noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_invalid;
    }
    m_rx_suspended.store(false, std::memory_order_relaxed);
    m_rx_returned_while_suspended = 0U;
    if (m_faulted)
    {
        return hal::error::k_io;
    }
    if (m_started)
    {
        return hal::error::k_ok;
    }
    const std::uint32_t maccr = m_env.bus->read32(m_desc->base, k_maccr);
    write_settled(k_maccr, maccr | k_maccr_te);
    write_settled(k_maccr, maccr | k_maccr_te | k_maccr_re);
    const std::uint32_t omr = m_env.bus->read32(m_desc->base, k_dmaomr);
    write_settled(k_dmaomr, omr | k_dmaomr_st);
    write_settled(k_dmaomr, omr | k_dmaomr_st | k_dmaomr_sr);
    m_env.irqs->enable_line(m_desc->irq, m_desc->irq_priority);
    m_started = true;
    if (m_env.bus->had_bus_fault())
    {
        // The engines may already run: stop them before reporting, so the arena is never left
        // owned by a DMA that stop() would skip. Clear the latched fault first so stop() can
        // tell a clean stop from a bus that is still faulting.
        m_env.bus->clear_bus_fault();
        const std::int32_t stop_rc = stop();
        return (stop_rc == hal::error::k_device_owned) ? stop_rc : hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_eth::stop() noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_invalid;
    }
    if (!m_started && !m_device_owned)
    {
        return hal::error::k_ok;
    }
    m_env.irqs->disable_line(m_desc->irq);
    // RM0385 §38.6.8 stop order: TX DMA, then wait for TX Stopped, then MAC TX/RX, then RX DMA.
    const std::uint32_t omr = m_env.bus->read32(m_desc->base, k_dmaomr);
    write_settled(k_dmaomr, omr & ~k_dmaomr_st);
    const std::int32_t tx_rc =
        core::wait_register_bits(*m_env.bus, m_desc->base, k_dmasr, k_dmasr_tps_mask, 0U,
                                 *m_env.clock, m_desc->stop_timeout_us, m_desc->max_polls);
    const std::uint32_t maccr = m_env.bus->read32(m_desc->base, k_maccr);
    write_settled(k_maccr, maccr & ~k_maccr_te);
    write_settled(k_maccr, maccr & ~(k_maccr_te | k_maccr_re));
    write_settled(k_dmaomr, omr & ~(k_dmaomr_st | k_dmaomr_sr));
    const std::int32_t rx_rc =
        core::wait_register_bits(*m_env.bus, m_desc->base, k_dmasr, k_dmasr_rps_mask, 0U,
                                 *m_env.clock, m_desc->stop_timeout_us, m_desc->max_polls);
    m_started = false;
    if (tx_rc != hal::error::k_ok || rx_rc != hal::error::k_ok)
    {
        // An engine still running may read or write the arena: the caller must keep it alive.
        // Mask its interrupts too, since nothing services the line once it is disabled.
        m_env.bus->write32(m_desc->base, k_dmaier, 0U);
        m_device_owned = true;
        return hal::error::k_device_owned;
    }
    m_device_owned = false;
    return hal::error::k_ok;
}

std::int32_t stm32_eth::deinit() noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_ok;
    }
    const std::int32_t stop_rc = stop();
    if (stop_rc == hal::error::k_device_owned)
    {
        return stop_rc;
    }
    m_env.bus->write32(m_desc->base, k_dmaier, 0U);
    m_env.irqs->disable_line(m_desc->irq);
    std::int32_t rc = release_clocks();
    if (m_leased && m_ownership != nullptr)
    {
        const std::int32_t lease_rc = m_ownership->release(m_lease_slot, m_owner_id);
        m_leased = (lease_rc != hal::error::k_ok);
        rc = (rc == hal::error::k_ok) ? lease_rc : rc;
    }
    m_initialized = false;
    m_faulted = false;
    return rc;
}

bool stm32_eth::is_initialized() const noexcept
{
    return m_initialized;
}

bool stm32_eth::is_started() const noexcept
{
    return m_started;
}

bool stm32_eth::is_faulted() const noexcept
{
    return m_faulted;
}

std::int32_t stm32_eth::set_link(const stm32_eth_link& link) noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_invalid;
    }
    m_link = link;
    const std::uint32_t keep =
        m_env.bus->read32(m_desc->base, k_maccr) & ~(k_maccr_fes | k_maccr_dm | k_maccr_rd);
    write_settled(k_maccr, keep | maccr_link_bits());
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

stm32_eth_link stm32_eth::link() const noexcept
{
    return m_link;
}

const std::array<std::uint8_t, 6U>& stm32_eth::mac_address() const noexcept
{
    return m_config.mac;
}

std::int32_t stm32_eth::wait_mdio_idle() noexcept
{
    return core::wait_register_bits(*m_env.bus, m_desc->base, k_macmiiar, k_miiar_mb, 0U,
                                    *m_env.clock, m_desc->mdio_timeout_us, m_desc->max_polls);
}

std::int32_t stm32_eth::mdio_read(std::uint8_t phy_addr, std::uint8_t reg,
                                  std::uint16_t& out) noexcept
{
    out = 0U;
    if (!m_initialized || phy_addr > 31U || reg > 31U)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idle_rc = wait_mdio_idle();
    if (idle_rc != hal::error::k_ok)
    {
        return idle_rc;
    }
    m_env.bus->write32(m_desc->base, k_macmiiar,
                       (static_cast<std::uint32_t>(phy_addr) << k_miiar_pa_shift) |
                           (static_cast<std::uint32_t>(reg) << k_miiar_mr_shift) |
                           (mdio_clock_range() << k_miiar_cr_shift) | k_miiar_mb);
    const std::int32_t done_rc = wait_mdio_idle();
    if (done_rc != hal::error::k_ok)
    {
        return done_rc;
    }
    out = static_cast<std::uint16_t>(m_env.bus->read32(m_desc->base, k_macmiidr) & 0xFFFFU);
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_eth::mdio_write(std::uint8_t phy_addr, std::uint8_t reg,
                                   std::uint16_t value) noexcept
{
    if (!m_initialized || phy_addr > 31U || reg > 31U)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idle_rc = wait_mdio_idle();
    if (idle_rc != hal::error::k_ok)
    {
        return idle_rc;
    }
    m_env.bus->write32(m_desc->base, k_macmiidr, value);
    m_env.bus->write32(m_desc->base, k_macmiiar,
                       (static_cast<std::uint32_t>(phy_addr) << k_miiar_pa_shift) |
                           (static_cast<std::uint32_t>(reg) << k_miiar_mr_shift) |
                           (mdio_clock_range() << k_miiar_cr_shift) | k_miiar_mw | k_miiar_mb);
    const std::int32_t done_rc = wait_mdio_idle();
    if (done_rc != hal::error::k_ok)
    {
        return done_rc;
    }
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void stm32_eth::reclaim_tx() noexcept
{
    // Collect every descriptor the DMA has handed back, oldest first, so the counters do not lag
    // behind the hardware until a slot is reused.
    for (std::uint32_t n = 0U; n < m_arena.tx_count && m_tx_in_flight[m_tx_tail]; ++n)
    {
        stm32_eth_dma_desc& d = m_arena.tx_descs[m_tx_tail];
        invalidate(&d, sizeof(d));
        const std::uint32_t status = d.des0;
        if ((status & k_des0_own) != 0U)
        {
            break;
        }
        m_tx_in_flight[m_tx_tail] = false;
        saturating_inc(((status & k_tdes0_es) != 0U) ? m_stats.tx_errors : m_stats.tx_frames);
        m_tx_tail = (m_tx_tail + 1U == m_arena.tx_count) ? 0U : m_tx_tail + 1U;
    }
}

std::int32_t stm32_eth::send(const std::uint8_t* frame, std::size_t length) noexcept
{
    if (m_faulted)
    {
        return hal::error::k_io;
    }
    if (!m_started)
    {
        return hal::error::k_invalid;
    }
    if (frame == nullptr || length < k_stm32_eth_min_frame_bytes ||
        length > k_stm32_eth_max_frame_bytes)
    {
        return hal::error::k_invalid;
    }
    reclaim_tx();
    const std::uint32_t index = m_tx_head;
    stm32_eth_dma_desc& d = m_arena.tx_descs[index];
    if (m_tx_in_flight[index])
    {
        saturating_inc(m_stats.tx_ring_full);
        return hal::error::k_again;
    }

    std::memcpy(&m_arena.tx_bufs[index][0], frame, length);
    clean(&m_arena.tx_bufs[index][0], whole_lines(length));

    d.des1 = static_cast<std::uint32_t>(length) & k_tdes1_tbs1_mask;
    d.des2 = dma_address(&m_arena.tx_bufs[index][0]);
    const std::uint32_t flags = k_tdes0_fs | k_tdes0_ls |
                                ((index + 1U == m_arena.tx_count) ? k_tdes0_ter : 0U) |
                                (m_config.tx_checksum_insertion ? k_tdes0_cic_full : 0U);
    d.des0 = flags;
    // OWN goes last, after every other descriptor word and the buffer are visible to the DMA.
    dmb();
    d.des0 = flags | k_des0_own;
    clean(&d, sizeof(d));
    dsb();
    m_tx_in_flight[index] = true;
    m_tx_head = (index + 1U == m_arena.tx_count) ? 0U : index + 1U;

    // A suspended TX DMA (no descriptor available) resumes on any write to DMATPDR.
    if ((m_env.bus->read32(m_desc->base, k_dmasr) & k_dmasr_tbus) != 0U)
    {
        m_env.bus->write32(m_desc->base, k_dmasr, k_dmasr_tbus);
    }
    m_env.bus->write32(m_desc->base, k_dmatpdr, 0U);
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void stm32_eth::give_rx_to_dma(std::uint32_t index) noexcept
{
    stm32_eth_dma_desc& d = m_arena.rx_descs[index];
    invalidate(&m_arena.rx_bufs[index][0], k_stm32_eth_buffer_bytes);
    d.des1 = static_cast<std::uint32_t>(k_stm32_eth_buffer_bytes) |
             ((index + 1U == m_arena.rx_count) ? k_rdes1_rer : 0U);
    dmb();
    d.des0 = k_des0_own;
    clean(&d, sizeof(d));
    dsb();
}

std::int32_t stm32_eth::recv(std::uint8_t* out, std::size_t capacity,
                             std::size_t& out_length) noexcept
{
    out_length = 0U;
    if (m_faulted)
    {
        return hal::error::k_io;
    }
    if (!m_started)
    {
        return hal::error::k_invalid;
    }
    if (out == nullptr)
    {
        return hal::error::k_invalid;
    }
    std::int32_t rc = hal::error::k_again;
    std::uint32_t recycled = 0U;
    for (std::uint32_t examined = 0U; examined < m_arena.rx_count; ++examined)
    {
        const std::uint32_t index = m_rx_head;
        stm32_eth_dma_desc& d = m_arena.rx_descs[index];
        invalidate(&d, sizeof(d));
        const std::uint32_t status = d.des0;
        if ((status & k_des0_own) != 0U)
        {
            break;
        }
        const bool whole = (status & (k_rdes0_fs | k_rdes0_ls)) == (k_rdes0_fs | k_rdes0_ls);
        const auto frame_len =
            static_cast<std::size_t>((status >> k_rdes0_fl_shift) & k_rdes0_fl_mask);
        bool delivered = false;
        if (!whole)
        {
            // Buffers hold a maximum-size frame, so a split frame is oversize or a DMA error.
            saturating_inc(m_stats.rx_fragmented);
        }
        else if ((status & k_rdes0_es) != 0U || frame_len <= k_fcs_bytes)
        {
            saturating_inc(m_stats.rx_errors);
        }
        else if ((frame_len - k_fcs_bytes) > capacity)
        {
            saturating_inc(m_stats.rx_dropped_too_large);
            rc = hal::error::k_no_mem;
            delivered = true;
        }
        else
        {
            const std::size_t payload = frame_len - k_fcs_bytes;
            invalidate(&m_arena.rx_bufs[index][0], whole_lines(payload));
            std::memcpy(out, &m_arena.rx_bufs[index][0], payload);
            out_length = payload;
            saturating_inc(m_stats.rx_frames);
            rc = hal::error::k_ok;
            delivered = true;
        }
        give_rx_to_dma(index);
        ++recycled;
        m_rx_head = (index + 1U == m_arena.rx_count) ? 0U : index + 1U;
        if (delivered)
        {
            break;
        }
    }
    if (recycled != 0U)
    {
        resume_rx_if_suspended(recycled);
    }
    return m_env.bus->had_bus_fault() ? hal::error::k_io : rc;
}

void stm32_eth::resume_rx_if_suspended(std::uint32_t recycled) noexcept
{
    // handle_irq() usually acknowledges DMASR.RBUS before recv() runs, so it latches
    // m_rx_suspended; a still-pending RBUS is folded into the latch here. A poll demand while RX
    // runs is not free on silicon: the DMA re-fetches the next descriptor, finds it CPU-owned
    // mid-ring and suspends. A suspended DMA is parked on the oldest descriptor, the first one
    // recycled, so resuming it straight away leaves it one descriptor ahead of the CPU, stalling
    // on every frame until the burst ends. Resume once half the ring is back or the ring drains.
    if ((m_env.bus->read32(m_desc->base, k_dmasr) & k_dmasr_rbus) != 0U)
    {
        m_env.bus->write32(m_desc->base, k_dmasr, k_dmasr_rbus);
        m_rx_suspended.store(true, std::memory_order_relaxed);
    }
    if (!m_rx_suspended.load(std::memory_order_acquire))
    {
        return;
    }
    m_rx_returned_while_suspended += recycled;
    stm32_eth_dma_desc& next = m_arena.rx_descs[m_rx_head];
    invalidate(&next, sizeof(next));
    const bool drained = (next.des0 & k_des0_own) != 0U;
    const std::uint32_t half = (m_arena.rx_count + 1U) / 2U;
    if (!drained && m_rx_returned_while_suspended < half)
    {
        return;
    }
    // Clear the latch before the poll demand: an RBUS after it latches again and is not lost.
    m_rx_suspended.store(false, std::memory_order_release);
    m_rx_returned_while_suspended = 0U;
    m_env.bus->write32(m_desc->base, k_dmarpdr, 0U);
}

void stm32_eth::set_rx_callback(stm32_eth_rx_callback callback, void* arg) noexcept
{
    const core::irq_lock_guard lock(*m_env.irq_guard);
    m_rx_callback = callback;
    m_rx_arg = arg;
}

bool stm32_eth::handle_irq() noexcept
{
    if (!m_initialized)
    {
        return false;
    }
    const std::uint32_t sr = m_env.bus->read32(m_desc->base, k_dmasr);
    const std::uint32_t handled = sr & k_dmasr_w1c_mask;
    if (handled == 0U)
    {
        return false;
    }
    // DMASR status bits are write-1-to-clear; write back only what was observed.
    m_env.bus->write32(m_desc->base, k_dmasr, handled);
    saturating_inc(m_stats.irqs);
    if ((handled & k_dmasr_rbus) != 0U)
    {
        saturating_inc(m_stats.rx_buffer_unavailable);
        m_rx_suspended.store(true, std::memory_order_release);
    }
    if ((handled & k_dmasr_ros) != 0U)
    {
        saturating_inc(m_stats.rx_overflow);
    }
    if ((handled & k_dmasr_tus) != 0U)
    {
        saturating_inc(m_stats.tx_underflow);
    }
    if ((handled & k_dmasr_fbes) != 0U)
    {
        // RM0385 §38.8.4: on a fatal bus error the DMA stops both engines; only a reset recovers.
        saturating_inc(m_stats.fatal_bus_errors);
        m_faulted = true;
    }
    if ((handled & k_dmasr_rs) != 0U && m_rx_callback != nullptr)
    {
        m_rx_callback(m_rx_arg);
    }
    return true;
}

const stm32_eth_stats& stm32_eth::stats() const noexcept
{
    return m_stats;
}

} // namespace hephaestus::drivers
