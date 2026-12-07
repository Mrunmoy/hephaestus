// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/gem_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>

namespace
{

using namespace hephaestus::drivers;
using namespace hephaestus::hal;
using namespace hephaestus::sim;

constexpr std::uintptr_t k_gem0_base = 0xE000B000U;
constexpr std::uint32_t k_net_ctrl = 0x000U;
constexpr std::uint32_t k_net_status = 0x008U;
constexpr std::uint32_t k_rx_status = 0x020U;
constexpr std::uint32_t k_isr = 0x024U;
constexpr std::uint32_t k_idr = 0x02CU;
constexpr std::uint32_t k_phy_maint = 0x034U;
constexpr std::uint32_t k_spec_addr1_bot = 0x088U;
constexpr std::uint32_t k_spec_addr1_top = 0x08CU;
constexpr std::uint32_t k_stat_frames_tx = 0x108U;
constexpr std::uint32_t k_stat_frames_rx = 0x158U;
constexpr std::uint32_t k_stat_rx_res_err = 0x1A0U;

struct fake_board_hooks final : public zynq_gem_board_hooks
{
    std::uint32_t mac_bot = 0x04030200U;
    std::uint32_t mac_top = 0x00000605U;
    std::uint16_t speed_code = 1U;
    bool full_duplex = true;
    bool read_speed_ok = true;
    bool prefer_called = false;
    std::uint8_t preferred_phy = 0xFFU;
    std::uint32_t tx_clk_calls = 0U;
    std::uint16_t last_speed_clk = 0xFFFFU;
    std::uint32_t gem_clk_ctrl = 0x00500801U;

    void read_mac_words(std::uint32_t& out_bot, std::uint32_t& out_top) noexcept override
    {
        out_bot = mac_bot;
        out_top = mac_top;
    }

    void phy_prefer_speed(std::uint8_t phy_addr) noexcept override
    {
        prefer_called = true;
        preferred_phy = phy_addr;
    }

    bool phy_read_speed_duplex(std::uint8_t, std::uint16_t& out_speed,
                               bool& out_fd) noexcept override
    {
        if (!read_speed_ok)
        {
            return false;
        }
        out_speed = speed_code;
        out_fd = full_duplex;
        return true;
    }

    void set_tx_ref_clk(hephaestus::core::mmio_bus&, std::uint16_t sc) noexcept override
    {
        ++tx_clk_calls;
        last_speed_clk = sc;
        if (sc == 2U)
        {
            gem_clk_ctrl = 0x00100801U;
        }
        else if (sc == 0U)
        {
            gem_clk_ctrl = 0x00A02801U;
        }
        else
        {
            gem_clk_ctrl = 0x00500801U;
        }
    }

    std::uint32_t read_gem_clk_ctrl(hephaestus::core::mmio_bus&) noexcept override
    {
        return gem_clk_ctrl;
    }
};

struct gem_arena_storage
{
    gem_bd tx_descs[gem_dma_arena::k_default_ring_size] = {};
    gem_bd rx_descs[gem_dma_arena::k_default_ring_size] = {};
    alignas(32)
        std::uint8_t tx_bufs[gem_dma_arena::k_default_ring_size][gem_dma_arena::k_buf_size] = {};
    alignas(32)
        std::uint8_t rx_bufs[gem_dma_arena::k_default_ring_size][gem_dma_arena::k_buf_size] = {};

    gem_dma_arena as_arena() noexcept
    {
        return gem_dma_arena{
            .tx_descs = tx_descs,
            .rx_descs = rx_descs,
            .tx_bufs = tx_bufs,
            .rx_bufs = rx_bufs,
            .ring_size = gem_dma_arena::k_default_ring_size,
        };
    }
};

std::size_t count_cache_ops(const sim_dma_cache_ops& cache, sim_dma_cache_ops::cache_op::kind k)
{
    std::size_t count = 0U;
    for (const auto& op : cache.ops())
    {
        if (op.type == k)
        {
            ++count;
        }
    }
    return count;
}

class gem_driver_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        sim.bus.add_window(k_gem0_base, 0x1000U, "gem0");
        sim.bus.poke32(k_gem0_base, k_net_status, 1U << 2U);
        sim.bus.set_register_rule(k_gem0_base, k_isr, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(k_gem0_base, k_rx_status, register_rule{.w1c_mask = 0xFFFFFFFFU});

        sim.bus.set_write_hook(
            k_gem0_base,
            [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                if (off == k_phy_maint)
                {
                    const std::uint8_t addr = static_cast<std::uint8_t>((val >> 23U) & 0x1FU);
                    const std::uint8_t r = static_cast<std::uint8_t>((val >> 18U) & 0x1FU);
                    const bool is_read = ((val >> 28U) & 0x3U) == 0x2U;
                    const bool is_write = ((val >> 28U) & 0x3U) == 0x1U;
                    if (is_write && addr == phy_addr)
                    {
                        phy_regs[r] = static_cast<std::uint16_t>(val & 0xFFFFU);
                    }
                    else if (is_read)
                    {
                        const std::uint16_t d = (addr == phy_addr) ? phy_regs[r] : 0xFFFFU;
                        reg_word = (val & ~0xFFFFU) | d;
                    }
                }
            });

        phy_regs[1] = 0x796DU;
        phy_regs[2] = 0x001CU;
        phy_regs[3] = 0xC915U;
    }

    sim_environment sim;
    fake_board_hooks hooks;
    gem_arena_storage storage;
    std::uint8_t phy_addr = 1U;
    std::array<std::uint16_t, 32> phy_regs{};
};

TEST_F(gem_driver_test, InitRejectsInvalidInstanceAndArenaAndProbesPhy)
{
    zynq_gem bad_arena_gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, gem_dma_arena{});
    EXPECT_EQ(bad_arena_gem.init(0U), error::k_invalid);

    zynq_gem gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, storage.as_arena());
    EXPECT_EQ(gem.init(1U), error::k_invalid);
    EXPECT_FALSE(gem.ready());

    EXPECT_EQ(gem.init(0U), error::k_ok);
    EXPECT_TRUE(gem.ready());
    EXPECT_EQ(gem.phy_addr(), 1U);
    EXPECT_TRUE(hooks.prefer_called);
    EXPECT_EQ(hooks.preferred_phy, 1U);
    EXPECT_EQ(hooks.tx_clk_calls, 1U);
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_spec_addr1_bot), hooks.mac_bot);
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_spec_addr1_top), hooks.mac_top);

    std::uint8_t mac[6] = {};
    gem.get_mac(mac);
    EXPECT_EQ(mac[0], 0x00U);
    EXPECT_EQ(mac[1], 0x02U);
    EXPECT_EQ(mac[5], 0x06U);

    gem.deinit();
    EXPECT_FALSE(gem.ready());
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_idr), 0x07FFU);
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_net_ctrl) & ((1U << 2U) | (1U << 3U)), 0U);
    EXPECT_FALSE(sim.irqs.is_enabled(54U));
}

TEST_F(gem_driver_test, PhyReadWriteBoundsDeadPhyAndTimeout)
{
    zynq_gem gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, storage.as_arena());
    std::uint16_t val = 0U;
    EXPECT_EQ(gem.phy_read(1U, 1U, &val), error::k_invalid);

    ASSERT_EQ(gem.init(0U), error::k_ok);
    EXPECT_EQ(gem.phy_read(32U, 1U, &val), error::k_invalid);
    EXPECT_EQ(gem.phy_read(1U, 32U, &val), error::k_invalid);
    EXPECT_EQ(gem.phy_read(1U, 1U, nullptr), error::k_invalid);
    EXPECT_EQ(gem.phy_write(32U, 0U, 0x1000U), error::k_invalid);

    EXPECT_EQ(gem.phy_read(5U, 1U, &val), error::k_io);
    EXPECT_EQ(gem.phy_write(1U, 4U, 0x01E1U), error::k_ok);
    EXPECT_EQ(phy_regs[4], 0x01E1U);

    zynq_gem_desc fast_desc = k_zynq7000_gem0_desc;
    fast_desc.phy_poll_timeout = 4U;
    zynq_gem fast_gem(fast_desc, sim.as_env(), hooks, storage.as_arena());
    ASSERT_EQ(fast_gem.init(0U), error::k_ok);
    sim.bus.poke32(k_gem0_base, k_net_status, 0U);
    EXPECT_EQ(fast_gem.phy_read(1U, 1U, &val), error::k_timed_out);
    EXPECT_EQ(fast_gem.phy_write(1U, 0U, 0U), error::k_timed_out);
}

TEST_F(gem_driver_test, LinkDoubleReadDebounceAndIrqHandling)
{
    zynq_gem gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, storage.as_arena());
    ASSERT_EQ(gem.init(0U), error::k_ok);
    EXPECT_TRUE(gem.link_up(0U));
    EXPECT_FALSE(gem.link_up(1U));

    struct cb_ctx
    {
        int calls = 0;
        gem_link_event last = gem_link_event::down;
    } ctx;

    auto on_evt = [](gem_link_event ev, void* arg)
    {
        auto* c = static_cast<cb_ctx*>(arg);
        ++c->calls;
        c->last = ev;
    };

    gem.link_interrupt_enable(on_evt, &ctx);
    EXPECT_TRUE(sim.irqs.is_enabled(54U));
    EXPECT_EQ(phy_regs[18], 1U << 10U);
    EXPECT_EQ(ctx.calls, 1);
    EXPECT_EQ(ctx.last, gem_link_event::up);

    phy_regs[1] = 0x7969U;
    gem.link_poll();
    EXPECT_EQ(ctx.calls, 1);
    gem.link_poll();
    EXPECT_EQ(ctx.calls, 2);
    EXPECT_EQ(ctx.last, gem_link_event::down);
    EXPECT_GE(gem.link_watch_ticks(), 3U);

    EXPECT_FALSE(gem.handle_irq(53U));
    EXPECT_FALSE(gem.handle_irq(54U));
    sim.bus.poke32(k_gem0_base, k_isr, 1U << 1U);
    EXPECT_TRUE(gem.handle_irq(54U));
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_isr), 0U);

    gem.link_interrupt_disable();
    EXPECT_FALSE(sim.irqs.is_enabled(54U));
    EXPECT_EQ(phy_regs[18], 0U);
    EXPECT_EQ(sim.bus.peek32(k_gem0_base, k_idr), 0x07FFU);
}

TEST_F(gem_driver_test, SendRecvDmaRingCacheOpsWrapAndProbe)
{
    zynq_gem_desc desc = k_zynq7000_gem0_desc;
    desc.tx_spin_timeout = 8U;
    zynq_gem gem(desc, sim.as_env(), hooks, storage.as_arena());
    ASSERT_EQ(gem.init(0U), error::k_ok);

    std::uint8_t frame[60] = {};
    frame[0] = 0xFFU;
    frame[12] = 0x08U;
    frame[13] = 0x06U;

    EXPECT_EQ(gem.send_raw(0U, nullptr, 60U), error::k_invalid);
    EXPECT_EQ(gem.send_raw(0U, frame, 13U), error::k_invalid);
    EXPECT_EQ(gem.send_raw(0U, frame, 1537U), error::k_invalid);

    const std::size_t cleans_before =
        count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::clean);
    for (std::uint32_t i = 0; i < gem_dma_arena::k_default_ring_size; ++i)
    {
        ASSERT_EQ(gem.send_raw(0U, frame, sizeof(frame)), error::k_ok);
    }
    EXPECT_GE(count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::clean) - cleans_before,
              gem_dma_arena::k_default_ring_size);

    EXPECT_NE(storage.tx_descs[gem_dma_arena::k_default_ring_size - 1U].status & (1U << 30U), 0U);
    EXPECT_EQ(storage.tx_descs[gem_dma_arena::k_default_ring_size - 1U].status & (1U << 31U), 0U);
    EXPECT_EQ(gem.send_raw(0U, frame, sizeof(frame)), error::k_busy);

    std::uint8_t rx_out[1536] = {};
    std::uint32_t rx_len = 0U;
    EXPECT_EQ(gem.recv_raw(0U, rx_out, sizeof(rx_out), &rx_len), error::k_again);

    storage.rx_bufs[3][0] = 0xAAU;
    storage.rx_bufs[3][13] = 0x08U;
    storage.rx_bufs[3][59] = 0x5AU;
    storage.rx_descs[3].status = (1U << 15U) | 60U;
    storage.rx_descs[3].addr |= 1U;
    sim.bus.poke32(k_gem0_base, k_rx_status, (1U << 0U) | (1U << 2U));
    sim.bus.poke32(k_gem0_base, k_stat_frames_rx, 1U);
    sim.bus.poke32(k_gem0_base, k_stat_frames_tx, 32U);
    sim.bus.poke32(k_gem0_base, k_stat_rx_res_err, 4U);

    const std::size_t inv_before =
        count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::invalidate);
    ASSERT_EQ(gem.recv_raw(0U, rx_out, sizeof(rx_out), &rx_len), error::k_ok);
    EXPECT_EQ(rx_len, 60U);
    EXPECT_EQ(rx_out[0], 0xAAU);
    EXPECT_EQ(rx_out[59], 0x5AU);
    EXPECT_GT(count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::invalidate),
              inv_before);
    EXPECT_EQ(storage.rx_descs[3].addr & 1U, 0U);

    gem_rx_probe probe{};
    gem.read_rx_probe(probe);
    EXPECT_EQ(probe.recv_ok, 1U);
    EXPECT_GE(probe.recv_again, 1U);
    EXPECT_EQ(probe.frames_rx, 1U);
    EXPECT_EQ(probe.frames_tx, 32U);
    EXPECT_EQ(probe.rx_resource_errors, 4U);
    EXPECT_GE(probe.rx_buf_na_hits, 1U);
    EXPECT_GE(probe.rx_overrun_hits, 1U);
    EXPECT_EQ(probe.gem_clk_ctrl, 0x00500801U);
}

TEST_F(gem_driver_test, BusFaultPropagatesIoError)
{
    zynq_gem gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, storage.as_arena());
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(gem.init(0U), error::k_io);
}

TEST_F(gem_driver_test, DeinitLeavesALiveTxDescriptorUntilTheUsedBitReturns)
{
    zynq_gem gem(k_zynq7000_gem0_desc, sim.as_env(), hooks, storage.as_arena());
    ASSERT_EQ(gem.init(0U), error::k_ok);
    const std::uint32_t addr = storage.tx_descs[0].addr;
    storage.tx_descs[0].status = 0U;
    gem.deinit();
    EXPECT_EQ(storage.tx_descs[0].status, 0U);
    EXPECT_EQ(storage.tx_descs[0].addr, addr);
    EXPECT_EQ(gem.init(0U), error::k_device_owned);
    EXPECT_EQ(storage.tx_descs[0].status, 0U);
    storage.tx_descs[0].status = 1U << 31U;
    EXPECT_EQ(gem.init(0U), error::k_ok);
}

} // namespace
