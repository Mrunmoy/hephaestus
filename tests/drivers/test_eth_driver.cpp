// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/drivers/eth_driver.hpp"
#include "hephaestus/drivers/eth_phy.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <vector>

namespace
{

namespace drv = hephaestus::drivers;
namespace hal = hephaestus::hal;
using cache_kind = hephaestus::sim::sim_dma_cache_ops::cache_op::kind;

constexpr std::uint32_t k_ring = 4U;

constexpr std::uint32_t k_maccr = 0x0000U;
constexpr std::uint32_t k_macffr = 0x0004U;
constexpr std::uint32_t k_macmiiar = 0x0010U;
constexpr std::uint32_t k_macmiidr = 0x0014U;
constexpr std::uint32_t k_maca0hr = 0x0040U;
constexpr std::uint32_t k_maca0lr = 0x0044U;
constexpr std::uint32_t k_dmabmr = 0x1000U;
constexpr std::uint32_t k_dmatpdr = 0x1004U;
constexpr std::uint32_t k_dmarpdr = 0x1008U;
constexpr std::uint32_t k_dmatdlar = 0x1010U;
constexpr std::uint32_t k_dmasr = 0x1014U;
constexpr std::uint32_t k_dmaomr = 0x1018U;
constexpr std::uint32_t k_dmaier = 0x101CU;

constexpr std::uint32_t k_own = 1U << 31U;

struct alignas(32) eth_arena_storage
{
    std::array<drv::stm32_eth_dma_desc, k_ring> tx_descs{};
    std::array<drv::stm32_eth_dma_desc, k_ring> rx_descs{};
    std::uint8_t tx_bufs[k_ring][drv::k_stm32_eth_buffer_bytes]{};
    std::uint8_t rx_bufs[k_ring][drv::k_stm32_eth_buffer_bytes]{};

    [[nodiscard]] drv::stm32_eth_arena arena() noexcept
    {
        return {tx_descs.data(), rx_descs.data(), tx_bufs, rx_bufs, k_ring, k_ring};
    }
};

/// Register model of the MAC, MDIO with one clause 22 PHY at address 0, and DMASR semantics.
struct eth_bench
{
    hephaestus::sim::sim_environment sim;
    hephaestus::core::environment env{sim.as_env()};
    drv::stm32_eth_descriptor desc{drv::k_stm32f746_eth_desc};
    eth_arena_storage storage{};
    hephaestus::core::ownership_table<2U> owners{sim.irq_guard};
    std::map<std::uint8_t, std::uint16_t> phy_regs{{0U, 0x3100U}, {1U, 0x7849U}, {2U, 0x0007U},
                                                   {3U, 0xC131U}, {4U, 0x01E1U}, {5U, 0x0000U}};
    bool ref_clock_present{true};
    bool mdio_stuck{false};
    bool phy_reset_stuck{false};
    std::uint32_t phy_reset_reads_left{0U};

    eth_bench()
    {
        desc.dma_reachable = nullptr; // Host addresses are not F746 addresses.
        sim.bus.add_window(desc.base, 0x1100U, "ETH");
        sim.bus.add_window(desc.syscfg_base, 0x40U, "SYSCFG");
        sim.clocks.set_clock_hz(desc.mac_clock_token, 216000000U);
        hephaestus::sim::register_rule sr{};
        sr.w1c_mask = 0x0001E7FFU;
        sr.read_only_mask = 0xFFFE0000U;
        sim.bus.set_register_rule(desc.base, k_dmasr, sr);
        sim.bus.set_write_hook(
            desc.base,
            [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                if (off == k_dmabmr && ref_clock_present)
                {
                    reg_word = val & ~1U;
                }
                if (off == k_macmiiar && (val & 1U) != 0U && !mdio_stuck)
                {
                    const auto reg = static_cast<std::uint8_t>((val >> 6U) & 0x1FU);
                    const auto pa = static_cast<std::uint8_t>((val >> 11U) & 0x1FU);
                    if ((val & 2U) != 0U)
                    {
                        if (pa == 0U)
                        {
                            auto v = static_cast<std::uint16_t>(
                                sim.bus.peek32(desc.base, k_macmiidr) & 0xFFFFU);
                            if (reg == 0U && (v & 0x8000U) != 0U && !phy_reset_stuck)
                            {
                                phy_reset_reads_left = 2U;
                            }
                            phy_regs[reg] = v;
                        }
                    }
                    else
                    {
                        std::uint16_t v = (pa == 0U) ? phy_regs[reg] : 0xFFFFU;
                        if (pa == 0U && reg == 0U && phy_reset_reads_left > 0U &&
                            --phy_reset_reads_left == 0U)
                        {
                            phy_regs[0U] = static_cast<std::uint16_t>(v & ~0x8000U);
                        }
                        sim.bus.poke32(desc.base, k_macmiidr, v);
                    }
                    reg_word = val & ~1U;
                }
            });
    }

    [[nodiscard]] drv::stm32_eth make(hephaestus::core::ownership_registry* reg = nullptr)
    {
        return drv::stm32_eth(desc, env, storage.arena(), reg, 0U, 7U);
    }

    [[nodiscard]] static drv::stm32_eth_config config()
    {
        drv::stm32_eth_config c{};
        c.mac = {0x02U, 0x43U, 0x48U, 0x46U, 0x07U, 0x46U};
        return c;
    }

    void complete_tx(std::uint32_t i, bool error = false)
    {
        std::uint32_t d = storage.tx_descs[i].des0 & ~k_own;
        d |= error ? (1U << 15U) : 0U;
        storage.tx_descs[i].des0 = d;
    }

    void deliver_rx(std::uint32_t i, const std::vector<std::uint8_t>& frame,
                    std::uint32_t extra_status = (1U << 9U) | (1U << 8U))
    {
        std::memcpy(storage.rx_bufs[i], frame.data(), frame.size());
        const auto fl = static_cast<std::uint32_t>(frame.size() + 4U);
        storage.rx_descs[i].des0 = (fl << 16U) | extra_status;
    }

    [[nodiscard]] std::vector<std::uint32_t> writes_to(std::uint32_t off) const
    {
        std::vector<std::uint32_t> out;
        for (const auto& r : sim.bus.trace())
        {
            if (r.is_write && r.base == desc.base && r.offset == off)
            {
                out.push_back(r.value);
            }
        }
        return out;
    }
};

std::vector<std::uint8_t> make_frame(std::size_t n, std::uint8_t seed)
{
    std::vector<std::uint8_t> f(n);
    for (std::size_t i = 0U; i < n; ++i)
    {
        f[i] = static_cast<std::uint8_t>(seed + i);
    }
    return f;
}

// ── Initialization ───────────────────────────────────────────

TEST(Stm32EthTest, InitProgramsRmiiMacFilterDmaAndRings)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);

    EXPECT_NE(b.sim.bus.peek32(b.desc.syscfg_base, 0x04U) & (1U << 23U), 0U);
    EXPECT_TRUE(b.sim.clocks.is_enabled(b.desc.syscfg_clock_token));
    EXPECT_TRUE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    EXPECT_TRUE(b.sim.clocks.is_enabled(b.desc.tx_clock_token));
    EXPECT_TRUE(b.sim.clocks.is_enabled(b.desc.rx_clock_token));

    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_maca0hr), 0x80004607U);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_maca0lr), 0x46484302U);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_macffr), 1U << 4U); // PAM, not promiscuous
    const std::uint32_t maccr = b.sim.bus.peek32(b.desc.base, k_maccr);
    EXPECT_NE(maccr & (1U << 14U), 0U);               // FES 100 Mbit/s
    EXPECT_NE(maccr & (1U << 11U), 0U);               // DM full duplex
    EXPECT_EQ(maccr & ((1U << 2U) | (1U << 3U)), 0U); // Not started yet

    const std::uint32_t bmr = b.sim.bus.peek32(b.desc.base, k_dmabmr);
    EXPECT_EQ((bmr >> 2U) & 0x1FU, 4U); // DSL = 4 words: 32-byte descriptor stride
    EXPECT_EQ((bmr >> 8U) & 0x3FU, 32U);
    EXPECT_NE(bmr & (1U << 25U), 0U); // AAB
    const std::uint32_t omr = b.sim.bus.peek32(b.desc.base, k_dmaomr);
    EXPECT_NE(omr & (1U << 21U), 0U); // TSF (ES0290 §2.14.4)
    EXPECT_NE(omr & (1U << 25U), 0U); // RSF
    for (const std::uint32_t w : b.writes_to(k_dmaomr))
    {
        EXPECT_EQ(w & (1U << 20U), 0U) << "FTF must never be written (ES0290 §2.14.3)";
    }
    EXPECT_EQ((b.sim.bus.peek32(b.desc.base, k_macmiiar) >> 2U) & 0x7U, 4U); // HCLK/102
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_dmatdlar),
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&b.storage.tx_descs[0])));
    EXPECT_NE(b.sim.bus.peek32(b.desc.base, k_dmaier) & (1U << 13U), 0U); // FBEIE

    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        EXPECT_NE(b.storage.rx_descs[i].des0 & k_own, 0U);
        EXPECT_EQ(b.storage.rx_descs[i].des1 & 0x1FFFU, 1536U);
        EXPECT_EQ(b.storage.tx_descs[i].des0 & k_own, 0U);
    }
    EXPECT_NE(b.storage.rx_descs[k_ring - 1U].des1 & (1U << 15U), 0U); // RER
    EXPECT_NE(b.storage.tx_descs[k_ring - 1U].des0 & (1U << 21U), 0U); // TER
    EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_busy);
}

TEST(Stm32EthTest, MiiSelectionAndMdioClockRangeFollowHclk)
{
    eth_bench b;
    b.sim.clocks.set_clock_hz(b.desc.mac_clock_token, 48000000U);
    b.sim.bus.poke32(b.desc.syscfg_base, 0x04U, 1U << 23U);
    drv::stm32_eth eth = b.make();
    drv::stm32_eth_config c = eth_bench::config();
    c.interface = drv::stm32_eth_interface::mii;
    ASSERT_EQ(eth.init(c), hal::error::k_ok);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.syscfg_base, 0x04U) & (1U << 23U), 0U);
    EXPECT_EQ((b.sim.bus.peek32(b.desc.base, k_macmiiar) >> 2U) & 0x7U, 3U); // HCLK/26
}

TEST(Stm32EthTest, ResetTimeoutWithoutPhyClockReleasesClocksAndLease)
{
    eth_bench b;
    b.ref_clock_present = false;
    drv::stm32_eth eth = b.make(&b.owners);
    EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_timed_out);
    EXPECT_FALSE(eth.is_initialized());
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.syscfg_clock_token));
    EXPECT_EQ(b.owners.active_count(), 0U);
}

TEST(Stm32EthTest, RejectsBadArenasUserspaceAndContendedLease)
{
    eth_bench b;
    {
        drv::stm32_eth_arena a = b.storage.arena();
        a.rx_count = 1U;
        drv::stm32_eth eth(b.desc, b.env, a);
        EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_invalid);
    }
    {
        drv::stm32_eth_arena a = b.storage.arena();
        a.tx_count = drv::k_stm32_eth_max_ring + 1U;
        drv::stm32_eth eth(b.desc, b.env, a);
        EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_invalid);
    }
    {
        drv::stm32_eth_arena a = b.storage.arena();
        a.rx_bufs = reinterpret_cast<std::uint8_t(*)[drv::k_stm32_eth_buffer_bytes]>(
            &b.storage.rx_bufs[0][4]);
        drv::stm32_eth eth(b.desc, b.env, a);
        EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_invalid);
    }
    {
        drv::stm32_eth_descriptor d = b.desc;
        d.dma_reachable = [](std::uintptr_t, std::size_t) noexcept { return false; };
        drv::stm32_eth eth(d, b.env, b.storage.arena());
        EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_invalid);
    }
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    {
        hephaestus::core::environment user_env =
            b.sim.as_env(hephaestus::core::execution_domain::authorized_userspace);
        drv::stm32_eth eth(b.desc, user_env, b.storage.arena());
        EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_perm);
    }
    ASSERT_EQ(b.owners.acquire(0U, 99U, hephaestus::core::execution_domain::bare_metal),
              hal::error::k_ok);
    drv::stm32_eth eth = b.make(&b.owners);
    EXPECT_NE(eth.init(eth_bench::config()), hal::error::k_ok);
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
}

TEST(Stm32EthTest, F746DescriptorRejectsItcmAndAcceptsDtcm)
{
    const drv::stm32_eth_descriptor& d = drv::k_stm32f746_eth_desc;
    ASSERT_NE(d.dma_reachable, nullptr);
    EXPECT_FALSE(d.dma_reachable(0x00000000U, 256U));
    EXPECT_TRUE(d.dma_reachable(0x20000000U, 4U * 1536U));
    EXPECT_TRUE(d.dma_reachable(0x20010000U, 4U * 1536U));
    EXPECT_EQ(d.base, 0x40028000U);
    EXPECT_EQ(d.irq, 61U);
}

// ── Start / errata ───────────────────────────────────────────

TEST(Stm32EthTest, StartOrderAndSettleDelayBetweenSameRegisterWrites)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    const std::uint64_t before = b.sim.clock.total_delay_us();
    b.sim.bus.clear_trace();
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    // Four writes (TE, RE, ST, SR), each followed by the ES0290 §2.14.5 settle delay.
    EXPECT_GE(b.sim.clock.total_delay_us() - before, 4U * b.desc.settle_us);
    const std::vector<std::uint32_t> maccr = b.writes_to(k_maccr);
    ASSERT_EQ(maccr.size(), 2U);
    EXPECT_NE(maccr[0] & (1U << 3U), 0U);
    EXPECT_EQ(maccr[0] & (1U << 2U), 0U);
    EXPECT_NE(maccr[1] & (1U << 2U), 0U);
    const std::vector<std::uint32_t> omr = b.writes_to(k_dmaomr);
    ASSERT_EQ(omr.size(), 2U);
    EXPECT_NE(omr[0] & (1U << 13U), 0U);
    EXPECT_EQ(omr[0] & (1U << 1U), 0U);
    EXPECT_NE(omr[1] & (1U << 1U), 0U);
    EXPECT_TRUE(b.sim.irqs.is_enabled(61U));
    EXPECT_TRUE(eth.is_started());
}

// ── Transmit ─────────────────────────────────────────────────

// Regression (NUCLEO-F746ZG, cached SRAM1 arena): cortex_m7_dcache_ops refuses ranges that do
// not cover whole lines, so a clean of exactly `length` bytes silently did nothing and the DMA
// sent stale buffer bytes. The TX clean must cover whole lines of the (exclusive) buffer.
TEST(Stm32EthTest, SendCleansWholeCacheLinesOfTheTxBuffer)
{
    eth_bench b;
    b.sim.cache.set_maintenance_line_bytes(32U);
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    for (std::size_t len : {std::size_t{60U}, std::size_t{98U}, std::size_t{1514U}})
    {
        b.sim.cache.clear();
        const std::vector<std::uint8_t> f = make_frame(len, 0x20U);
        ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
        bool cleaned = false;
        for (const auto& op : b.sim.cache.ops())
        {
            const auto first = reinterpret_cast<std::uintptr_t>(b.storage.tx_bufs[0]);
            const auto last = first + sizeof(b.storage.tx_bufs) - 1U;
            if (op.type == cache_kind::clean && op.addr >= first && op.addr <= last)
            {
                EXPECT_EQ(op.addr % 32U, 0U);
                EXPECT_EQ(op.size % 32U, 0U) << "len " << len;
                EXPECT_GE(op.size, len);
                EXPECT_LE(op.size, drv::k_stm32_eth_buffer_bytes);
                cleaned = true;
            }
        }
        EXPECT_TRUE(cleaned) << "len " << len;
    }
}

TEST(Stm32EthTest, SendFillsDescriptorCleansBufferAndSetsOwnLast)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    const std::vector<std::uint8_t> f = make_frame(60U, 0x10U);
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_invalid); // Not started
    ASSERT_EQ(eth.start(), hal::error::k_ok);

    b.sim.cache.clear();
    b.sim.bus.clear_trace();
    ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
    const drv::stm32_eth_dma_desc& d = b.storage.tx_descs[0];
    EXPECT_EQ(d.des0 & (k_own | (1U << 29U) | (1U << 28U)), k_own | (1U << 29U) | (1U << 28U));
    EXPECT_EQ(d.des1 & 0x1FFFU, 60U);
    EXPECT_EQ(std::memcmp(b.storage.tx_bufs[0], f.data(), f.size()), 0);
    EXPECT_EQ(b.writes_to(k_dmatpdr).size(), 1U);

    // Buffer clean, then DMB, then descriptor clean, then DSB.
    const auto ops = b.sim.cache.ops();
    const auto buf = reinterpret_cast<std::uintptr_t>(b.storage.tx_bufs[0]);
    const auto desc0 = reinterpret_cast<std::uintptr_t>(&b.storage.tx_descs[0]);
    std::vector<cache_kind> seq;
    for (const auto& op : ops)
    {
        if ((op.type == cache_kind::clean && (op.addr == buf || op.addr == desc0)) ||
            op.type == cache_kind::dmb || op.type == cache_kind::dsb)
        {
            seq.push_back(op.type);
        }
    }
    const std::vector<cache_kind> expected{cache_kind::clean, cache_kind::dmb, cache_kind::clean,
                                           cache_kind::dsb};
    EXPECT_EQ(seq, expected);

    EXPECT_EQ(eth.send(f.data(), 13U), hal::error::k_invalid);
    EXPECT_EQ(eth.send(f.data(), 1515U), hal::error::k_invalid);
    EXPECT_EQ(eth.send(nullptr, 60U), hal::error::k_invalid);
}

TEST(Stm32EthTest, TxRingExhaustionIsBoundedAndRecoversAfterCompletion)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    const std::vector<std::uint8_t> f = make_frame(64U, 0U);
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
    }
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_again);
    EXPECT_EQ(eth.stats().tx_ring_full, 1U);
    b.complete_tx(0U);
    b.complete_tx(1U, true);
    ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
    EXPECT_EQ(eth.stats().tx_frames, 1U);
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
    EXPECT_EQ(eth.stats().tx_errors, 1U);
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_again);
}

TEST(Stm32EthTest, SuspendedTxDmaIsResumed)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    b.sim.bus.poke32(b.desc.base, k_dmasr, 1U << 2U); // TBUS
    const std::vector<std::uint8_t> f = make_frame(64U, 0U);
    ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_dmasr) & (1U << 2U), 0U);
}

// ── Receive ──────────────────────────────────────────────────

// Same rule as SendCleansWholeCacheLinesOfTheTxBuffer: an invalidate of exactly the payload
// length is refused on Cortex-M7, so the copy could read stale lines of a cached arena.
TEST(Stm32EthTest, RecvStripsFcsRecyclesDescriptorAndInvalidatesBuffer)
{
    eth_bench b;
    b.sim.cache.set_maintenance_line_bytes(32U);
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    std::array<std::uint8_t, 1514U> out{};
    std::size_t len = 99U;
    EXPECT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_again);
    EXPECT_EQ(len, 0U);

    const std::vector<std::uint8_t> f = make_frame(98U, 0x40U);
    b.deliver_rx(0U, f);
    b.sim.cache.clear();
    ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok);
    EXPECT_EQ(len, 98U);
    EXPECT_EQ(std::memcmp(out.data(), f.data(), f.size()), 0);
    EXPECT_NE(b.storage.rx_descs[0].des0 & k_own, 0U);
    // Order: descriptor invalidate (read status), payload invalidate over whole lines (copy),
    // then the descriptor clean that hands it back to the DMA with OWN set.
    const auto ops = b.sim.cache.ops();
    const auto buf = reinterpret_cast<std::uintptr_t>(b.storage.rx_bufs[0]);
    const auto desc0 = reinterpret_cast<std::uintptr_t>(&b.storage.rx_descs[0]);
    std::size_t desc_read = ops.size();
    std::size_t payload = ops.size();
    std::size_t desc_return = ops.size();
    for (std::size_t i = 0U; i < ops.size(); ++i)
    {
        const auto& op = ops[i];
        if (op.type == cache_kind::invalidate && op.addr == desc0 && desc_read == ops.size())
        {
            desc_read = i;
        }
        if (op.type == cache_kind::invalidate && op.addr == buf && payload == ops.size())
        {
            payload = i;
            EXPECT_EQ(op.size % 32U, 0U);
            EXPECT_GE(op.size, 98U);
            EXPECT_LE(op.size, drv::k_stm32_eth_buffer_bytes);
        }
        if (op.type == cache_kind::clean && op.addr == desc0)
        {
            desc_return = i;
        }
    }
    EXPECT_EQ(buf % 32U, 0U);
    ASSERT_LT(payload, ops.size());
    EXPECT_LT(desc_read, payload);
    EXPECT_LT(payload, desc_return);
    EXPECT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_again);
    EXPECT_EQ(eth.stats().rx_frames, 1U);
}

TEST(Stm32EthTest, RecvDropsErroredFragmentedAndOversizeFrames)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    std::array<std::uint8_t, 128U> out{};
    std::size_t len = 0U;

    b.deliver_rx(0U, make_frame(60U, 0U), (1U << 9U) | (1U << 8U) | (1U << 15U)); // ES (CRC)
    b.deliver_rx(1U, make_frame(60U, 0U), (1U << 9U));                            // FS only
    b.deliver_rx(2U, make_frame(64U, 7U));
    ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok);
    EXPECT_EQ(len, 64U);
    EXPECT_EQ(out[0], 7U);
    EXPECT_EQ(eth.stats().rx_errors, 1U);
    EXPECT_EQ(eth.stats().rx_fragmented, 1U);

    b.deliver_rx(3U, make_frame(200U, 0U));
    EXPECT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_no_mem);
    EXPECT_EQ(len, 0U);
    EXPECT_EQ(eth.stats().rx_dropped_too_large, 1U);
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        EXPECT_NE(b.storage.rx_descs[i].des0 & k_own, 0U) << i;
    }
}

TEST(Stm32EthTest, RecvExaminesAtMostOneRingAndResumesSuspendedRxDma)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        b.deliver_rx(i, make_frame(60U, 0U), (1U << 9U) | (1U << 8U) | (1U << 15U));
    }
    b.sim.bus.poke32(b.desc.base, k_dmasr, 1U << 7U); // RBUS
    std::array<std::uint8_t, 1514U> out{};
    std::size_t len = 0U;
    b.sim.bus.clear_trace();
    EXPECT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_again);
    EXPECT_EQ(eth.stats().rx_errors, k_ring);
    EXPECT_EQ(b.writes_to(k_dmarpdr).size(), 1U);
}

// The ETH IRQ acknowledges RBUS (write-1-to-clear) before recv() runs, so recv() cannot rely on
// seeing RBUS in DMASR: handle_irq() latches it and recv() issues the poll demand from the latch.
// A suspended DMA is parked on the oldest descriptor, the first one recv() recycles. Resuming it
// after that one recycle lets it fill it and suspend on the next, still CPU-owned, so RX stays one
// descriptor ahead and stalls per frame for the rest of a burst (NUCLEO-F746ZG: ~1920 RBUS in a
// 2000-frame burst). recv() resumes it once half the ring is back.
TEST(Stm32EthTest, RecvResumesSuspendedRxDmaOnceHalfTheRingIsBack)
{
    static_assert(k_ring >= 2U, "the test needs a ring that has a half");
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        b.deliver_rx(i, make_frame(60U, static_cast<std::uint8_t>(i)));
    }
    b.sim.bus.poke32(b.desc.base, k_dmasr, (1U << 16U) | (1U << 7U)); // NIS | RBUS
    ASSERT_TRUE(eth.handle_irq());
    ASSERT_EQ(b.sim.bus.peek32(b.desc.base, k_dmasr) & (1U << 7U), 0U);
    std::array<std::uint8_t, 1514U> out{};
    std::size_t len = 0U;
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        b.sim.bus.clear_trace();
        ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok) << i;
        EXPECT_EQ(out[0], static_cast<std::uint8_t>(i));
        const std::size_t expected = (i + 1U == k_ring / 2U) ? 1U : 0U;
        EXPECT_EQ(b.writes_to(k_dmarpdr).size(), expected) << i;
    }
    b.sim.bus.clear_trace();
    EXPECT_EQ(eth.recv(nullptr, 0U, len), hal::error::k_invalid);
    EXPECT_TRUE(b.writes_to(k_dmarpdr).empty()); // Nothing recycled, no poll demand.
}

// With fewer frames waiting than half the ring, recv() resumes the DMA when it drains the ring.
TEST(Stm32EthTest, RecvResumesSuspendedRxDmaWhenTheRingDrains)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    b.deliver_rx(0U, make_frame(60U, 9U));
    b.sim.bus.poke32(b.desc.base, k_dmasr, (1U << 16U) | (1U << 7U)); // NIS | RBUS
    ASSERT_TRUE(eth.handle_irq());
    b.sim.bus.clear_trace();
    std::array<std::uint8_t, 1514U> out{};
    std::size_t len = 0U;
    ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok);
    EXPECT_EQ(b.writes_to(k_dmarpdr).size(), 1U);
    // The latch is consumed: a later frame while RX runs issues no poll demand.
    b.deliver_rx(1U, make_frame(60U, 10U));
    b.sim.bus.clear_trace();
    ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok);
    EXPECT_TRUE(b.writes_to(k_dmarpdr).empty());
}

// A poll demand on every recycled descriptor makes the silicon RX DMA re-fetch a CPU-owned
// descriptor and suspend once per frame (seen on NUCLEO-F746ZG: 1916 RBUS in a 2000-frame
// burst). While RX is running, recv() must not issue one.
TEST(Stm32EthTest, RecvIssuesNoPollDemandWhileRxIsRunning)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    std::array<std::uint8_t, 1514U> out{};
    for (std::uint32_t i = 0U; i < k_ring; ++i)
    {
        b.deliver_rx(i, make_frame(60U, static_cast<std::uint8_t>(i)));
        b.sim.bus.clear_trace();
        std::size_t len = 0U;
        ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok) << i;
        EXPECT_TRUE(b.writes_to(k_dmarpdr).empty()) << i;
    }
}

TEST(Stm32EthTest, RingsWrapOverManyFrames)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    std::array<std::uint8_t, 1514U> out{};
    for (std::uint32_t n = 0U; n < 10U * k_ring; ++n)
    {
        const std::uint32_t i = n % k_ring;
        const std::vector<std::uint8_t> f = make_frame(64U + n, static_cast<std::uint8_t>(n));
        ASSERT_EQ(eth.send(f.data(), f.size()), hal::error::k_ok) << n;
        EXPECT_EQ(std::memcmp(b.storage.tx_bufs[i], f.data(), f.size()), 0);
        b.complete_tx(i);
        b.deliver_rx(i, f);
        std::size_t len = 0U;
        ASSERT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_ok) << n;
        ASSERT_EQ(len, f.size());
        EXPECT_EQ(std::memcmp(out.data(), f.data(), f.size()), 0);
    }
    EXPECT_EQ(eth.stats().rx_frames, 10U * k_ring);
    EXPECT_EQ(eth.stats().tx_frames, 10U * k_ring - 1U); // Last one not reclaimed yet.
}

// ── Stop / ownership ─────────────────────────────────────────

TEST(Stm32EthTest, StopThatNeverReachesStoppedReturnsDeviceOwnedAndKeepsResources)
{
    eth_bench b;
    drv::stm32_eth eth = b.make(&b.owners);
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    b.sim.bus.poke32(b.desc.base, k_dmasr, 3U << 20U); // TPS stuck "running"
    EXPECT_EQ(eth.stop(), hal::error::k_device_owned);
    // Nothing services the line any more, so the DMA must not keep raising interrupts.
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_dmaier), 0U);
    EXPECT_FALSE(b.sim.irqs.is_enabled(61U));
    EXPECT_EQ(eth.deinit(), hal::error::k_device_owned);
    EXPECT_TRUE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    EXPECT_EQ(b.owners.active_count(), 1U);
    const std::vector<std::uint8_t> f = make_frame(64U, 0U);
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_invalid);

    b.sim.bus.poke32(b.desc.base, k_dmasr, 0U);
    EXPECT_EQ(eth.deinit(), hal::error::k_ok);
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    EXPECT_EQ(b.owners.active_count(), 0U);
    EXPECT_FALSE(b.sim.irqs.is_enabled(61U));
}

TEST(Stm32EthTest, BusFaultDuringStartStopsTheEnginesAgain)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    // One faulting access during start: the engines are stopped again and the fault reported.
    b.sim.bus.clear_trace();
    b.sim.bus.inject_bus_fault_after(1U);
    EXPECT_EQ(eth.start(), hal::error::k_io);
    EXPECT_FALSE(eth.is_started());
    EXPECT_FALSE(b.sim.irqs.is_enabled(61U));
    // The start writes (ST, SR) are followed by the stop writes that clear them again.
    const std::vector<std::uint32_t> omr = b.writes_to(k_dmaomr);
    ASSERT_GE(omr.size(), 3U);
    EXPECT_EQ(omr.back() & ((1U << 13U) | (1U << 1U)), 0U);

    // A bus that keeps faulting cannot confirm Stopped: the arena stays owned.
    b.sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(eth.start(), hal::error::k_device_owned);
    EXPECT_EQ(eth.deinit(), hal::error::k_device_owned);
    b.sim.bus.set_force_bus_fault(false);
    b.sim.bus.clear_bus_fault();
    EXPECT_EQ(eth.deinit(), hal::error::k_ok);
}

TEST(Stm32EthTest, DeinitReportsAClockReleaseFailureAndStillGatesTheOthers)
{
    eth_bench b;
    drv::stm32_eth eth = b.make(&b.owners);
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    // Someone else gated the MAC clock: the driver's own disable then fails.
    ASSERT_EQ(b.sim.clocks.disable_peripheral(b.desc.mac_clock_token), hal::error::k_ok);
    EXPECT_EQ(eth.deinit(), hal::error::k_no_entry);
    EXPECT_FALSE(eth.is_initialized());
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.tx_clock_token));
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.rx_clock_token));
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.syscfg_clock_token));
    EXPECT_EQ(b.owners.active_count(), 0U);
    EXPECT_EQ(eth.stats().clock_release_failures, 1U);
}

TEST(Stm32EthTest, RxChecksumOffloadIsRefusedWithoutEnhancedDescriptors)
{
    eth_bench b;
    drv::stm32_eth eth = b.make(&b.owners);
    drv::stm32_eth_config c = eth_bench::config();
    c.rx_checksum_offload = true;
    EXPECT_EQ(eth.init(c), hal::error::k_no_sys);
    EXPECT_FALSE(eth.is_initialized());
    EXPECT_FALSE(b.sim.clocks.is_enabled(b.desc.mac_clock_token));
    EXPECT_EQ(b.owners.active_count(), 0U);
}

TEST(Stm32EthTest, CleanStopClearsTransmitBeforeReceive)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    b.sim.bus.clear_trace();
    ASSERT_EQ(eth.stop(), hal::error::k_ok);
    const std::vector<std::uint32_t> omr = b.writes_to(k_dmaomr);
    ASSERT_EQ(omr.size(), 2U);
    EXPECT_EQ(omr[0] & (1U << 13U), 0U); // ST cleared first
    EXPECT_NE(omr[0] & (1U << 1U), 0U);  // SR still set
    EXPECT_EQ(omr[1] & (1U << 1U), 0U);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_maccr) & 0xCU, 0U);
    EXPECT_FALSE(eth.is_started());
    ASSERT_EQ(eth.start(), hal::error::k_ok); // Restart after a clean stop.
    EXPECT_EQ(eth.deinit(), hal::error::k_ok);
}

// ── Interrupts ───────────────────────────────────────────────

TEST(Stm32EthTest, IrqAcknowledgesOnlyObservedBitsAndLatchesFatalBusError)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    int calls = 0;
    eth.set_rx_callback([](void* arg) noexcept { ++*static_cast<int*>(arg); }, &calls);

    EXPECT_FALSE(eth.handle_irq());
    b.sim.bus.poke32(b.desc.base, k_dmasr, (1U << 16U) | (1U << 6U) | (1U << 7U) | (3U << 17U));
    EXPECT_TRUE(eth.handle_irq());
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(eth.stats().rx_buffer_unavailable, 1U);
    EXPECT_EQ(b.sim.bus.peek32(b.desc.base, k_dmasr), 3U << 17U); // RPS state untouched

    b.sim.bus.poke32(b.desc.base, k_dmasr, (1U << 15U) | (1U << 13U) | (1U << 4U) | (1U << 5U));
    EXPECT_TRUE(eth.handle_irq());
    EXPECT_TRUE(eth.is_faulted());
    EXPECT_EQ(eth.stats().fatal_bus_errors, 1U);
    EXPECT_EQ(eth.stats().rx_overflow, 1U);
    EXPECT_EQ(eth.stats().tx_underflow, 1U);
    const std::vector<std::uint8_t> f = make_frame(64U, 0U);
    std::array<std::uint8_t, 64U> out{};
    std::size_t len = 0U;
    // Faulted is an I/O condition that needs deinit + init, not an unsupported feature.
    EXPECT_EQ(eth.send(f.data(), f.size()), hal::error::k_io);
    EXPECT_EQ(eth.recv(out.data(), out.size(), len), hal::error::k_io);
    EXPECT_EQ(eth.start(), hal::error::k_io);
    EXPECT_EQ(eth.deinit(), hal::error::k_ok);
    EXPECT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    EXPECT_FALSE(eth.is_faulted());
}

TEST(Stm32EthTest, SetLinkReprogramsSpeedAndDuplex)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    EXPECT_EQ(eth.set_link({}), hal::error::k_invalid); // Not initialized
    EXPECT_EQ(eth.start(), hal::error::k_invalid);
    EXPECT_EQ(eth.stop(), hal::error::k_invalid);
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    ASSERT_EQ(eth.start(), hal::error::k_ok);
    ASSERT_EQ(eth.set_link({false, false}), hal::error::k_ok);
    const std::uint32_t maccr = b.sim.bus.peek32(b.desc.base, k_maccr);
    EXPECT_EQ(maccr & ((1U << 14U) | (1U << 11U) | (1U << 9U)), 0U);
    EXPECT_EQ(maccr & 0xCU, 0xCU); // TE/RE kept
    EXPECT_FALSE(eth.link().speed_100);
}

// ── MDIO and generic PHY helpers ─────────────────────────────

TEST(Stm32EthTest, MdioReadWriteAndClause22Helpers)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    std::uint16_t v = 0U;
    EXPECT_EQ(eth.mdio_read(0U, 1U, v), hal::error::k_invalid); // Not initialized
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    EXPECT_EQ(eth.mdio_read(32U, 1U, v), hal::error::k_invalid);

    std::uint32_t id = 0U;
    ASSERT_EQ(drv::phy_read_id(eth, 0U, id), hal::error::k_ok);
    EXPECT_EQ(id, 0x0007C131U);
    EXPECT_EQ(drv::phy_read_id(eth, 5U, id), hal::error::k_no_entry);

    ASSERT_EQ(drv::phy_soft_reset(eth, 0U, b.sim.clock, 10000U, 100U), hal::error::k_ok);
    ASSERT_EQ(drv::phy_start_autoneg(eth, 0U), hal::error::k_ok);
    EXPECT_EQ(b.phy_regs[4U], 0x01E1U);
    EXPECT_EQ(b.phy_regs[0U], 0x1200U);

    drv::phy_link_status link{};
    b.phy_regs[1U] = 0x7809U; // Link down, AN not complete
    ASSERT_EQ(drv::phy_read_link(eth, 0U, link), hal::error::k_ok);
    EXPECT_FALSE(link.up);
    b.phy_regs[1U] = 0x782DU; // Link up, AN complete
    b.phy_regs[5U] = 0x45E1U;
    ASSERT_EQ(drv::phy_read_link(eth, 0U, link), hal::error::k_ok);
    EXPECT_TRUE(link.up);
    EXPECT_TRUE(link.speed_100);
    EXPECT_TRUE(link.full_duplex);

    b.mdio_stuck = true;
    b.sim.bus.poke32(b.desc.base, k_macmiiar, 1U);
    EXPECT_EQ(eth.mdio_read(0U, 1U, v), hal::error::k_timed_out);
    EXPECT_EQ(eth.mdio_write(0U, 0U, 0U), hal::error::k_timed_out);
}

TEST(EthPhyTest, AutonegResolutionPicksHighestCommonAbility)
{
    using drv::phy_resolve_autoneg;
    static_assert(phy_resolve_autoneg(0x01E1U, 0x01E1U).speed_100);
    EXPECT_TRUE(phy_resolve_autoneg(0x01E1U, 0x0081U).speed_100);
    EXPECT_FALSE(phy_resolve_autoneg(0x01E1U, 0x0081U).full_duplex);
    EXPECT_FALSE(phy_resolve_autoneg(0x01E1U, 0x0041U).speed_100);
    EXPECT_TRUE(phy_resolve_autoneg(0x01E1U, 0x0041U).full_duplex);
    EXPECT_TRUE(phy_resolve_autoneg(0x0021U, 0x0021U).up);
    EXPECT_FALSE(phy_resolve_autoneg(0x0101U, 0x0021U).up);
}

TEST(EthPhyTest, ForcedModeReadsBmcrAndResetTimesOut)
{
    eth_bench b;
    drv::stm32_eth eth = b.make();
    ASSERT_EQ(eth.init(eth_bench::config()), hal::error::k_ok);
    b.phy_regs[0U] = 0x0100U; // AN off, 10 Mbit/s full duplex
    b.phy_regs[1U] = 0x7809U | 0x0004U;
    drv::phy_link_status link{};
    ASSERT_EQ(drv::phy_read_link(eth, 0U, link), hal::error::k_ok);
    EXPECT_TRUE(link.up);
    EXPECT_FALSE(link.speed_100);
    EXPECT_TRUE(link.full_duplex);

    // A PHY that never clears BMCR.RESET: the helper gives up within its bound.
    b.phy_regs[0U] = 0x8000U;
    b.phy_reset_stuck = true;
    EXPECT_EQ(drv::phy_soft_reset(eth, 0U, b.sim.clock, 1000000U, 50U), hal::error::k_timed_out);
}

} // namespace
