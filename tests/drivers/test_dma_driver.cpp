// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/drivers/mdma_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{

TEST(DmaDriverTest, Stm32DmaV2ValidationStreamSetupCacheAndIsr)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma1_base, 0x100U, "DMA1");
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");

    hephaestus::core::ownership_table<16U> owners(sim.irq_guard);
    hephaestus::drivers::stm32_dma_v2 dma(desc, env, &owners, 1U);

    // DMA1 cannot perform memory-to-memory per RM0090 §10.3.1.
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    EXPECT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_no_sys);

    // DMA2 rejects circular + memory_to_memory per RM0090 §10.3.7.
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.circular = true;
    EXPECT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_invalid);

    // Valid DMA2 stream 4 M2M half-transfer setup.
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = false;
    cfg.half_transfer_interrupt = true;
    cfg.peripheral_size = hephaestus::hal::dma_data_size::word;
    cfg.memory_size = hephaestus::hal::dma_data_size::word;
    cfg.peripheral_increment = true;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    // Ownership check blocks second driver from taking stream 4.
    hephaestus::drivers::stm32_dma_v2 other(desc, env, &owners, 2U);
    EXPECT_EQ(other.init_stream(cfg), hephaestus::hal::error::k_busy);

    // Invalid start args rejected.
    EXPECT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x20001000U, 0x20002000U, 0U, nullptr,
                                 nullptr),
              hephaestus::hal::error::k_invalid);
    EXPECT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0U, 0x20002000U, 16U, nullptr, nullptr),
        hephaestus::hal::error::k_invalid);

    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x20001000U, 0x20002000U, 32U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(dma.is_busy(cfg.controller, cfg.stream));
    EXPECT_TRUE(sim.irqs.is_enabled(desc.dma2_irqs[4]));

    // Cache clean on src, invalidate on dst, and DSB before EN=1.
    const auto cache_ops = sim.cache.ops();
    ASSERT_GE(cache_ops.size(), 3U);
    EXPECT_EQ(cache_ops[0].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean);
    EXPECT_EQ(cache_ops[1].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);

    // Active stream rejects concurrent start_transfer without clobbering.
    EXPECT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x20003000U, 0x20004000U, 8U, cb, &cb_flags),
        hephaestus::hal::error::k_busy);

    // Non-circular completion clears EN before the IRQ. HTIF + TCIF + DMEIF in HISR.
    const std::uintptr_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.poke32(desc.dma2_base, static_cast<std::uint32_t>(s4_cr), 0U);
    sim.bus.poke32(desc.dma2_base, 0x04U, (1U << 4U) | (1U << 5U) | (1U << 2U));
    dma.handle_irq(1U, 4U);
    std::uint32_t dst_invalidates = 0U;
    for (const auto& op : sim.cache.ops())
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == 0x20002000U && op.size == 128U)
        {
            ++dst_invalidates;
        }
    }
    EXPECT_EQ(dst_invalidates, 2U);
    EXPECT_EQ(cb_flags, hephaestus::hal::k_dma_flag_half | hephaestus::hal::k_dma_flag_complete |
                            hephaestus::hal::k_dma_flag_error);
    EXPECT_EQ(sim.bus.peek32(desc.dma2_base, 0x0CU), 0x3DU); // HIFCR cleared all 5 flags

    // Bounded timeout when CR.EN refuses to clear in stop_stream.
    sim.bus.set_register_rule(desc.dma2_base, static_cast<std::uint32_t>(s4_cr),
                              {1U, 1U, 0U, 0U}); // EN bit stuck read-only 1
    EXPECT_EQ(dma.stop_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(dma.release_stream(cfg.controller, cfg.stream),
              hephaestus::hal::error::k_device_owned);
}

TEST(DmaDriverTest, Pl330NestedMicrocodeHandlesLargeCountsWithoutOverflow)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_pl330_desc;
    sim.bus.add_window(desc.base, 0x1000U, "PL330");

    // Track DBGINST0 commands (DMAGO vs DMAKILL).
    std::vector<std::uint32_t> dbg_inst0_log;
    sim.bus.set_write_hook(desc.base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0xD08U)
                               {
                                   dbg_inst0_log.push_back(val);
                               }
                               else if (off == 0xD04U && !dbg_inst0_log.empty()) // DBGCMD executes
                               {
                                   const std::uint32_t op = (dbg_inst0_log.back() >> 16U) & 0xFFU;
                                   sim.bus.poke32(desc.base, 0x100U, (op == 0x01U) ? 0U : 1U);
                               }
                           });

    hephaestus::drivers::pl330_dma pl330(desc, env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    EXPECT_EQ(pl330.init(cfg), hephaestus::hal::error::k_no_sys);

    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    cfg.peripheral_increment = true;
    cfg.memory_increment = true;
    ASSERT_EQ(pl330.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x030U), 1U);

    // Test sizes across old 3840-byte overflow threshold up to 65535 bytes!
    for (const std::uint16_t count :
         {std::uint16_t{1U}, std::uint16_t{255U}, std::uint16_t{256U}, std::uint16_t{257U},
          std::uint16_t{4096U}, std::uint16_t{65535U}})
    {
        std::uint8_t cb_flags = 0U;
        auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) = flags; };

        ASSERT_EQ(pl330.start_async(0x10000000U, 0x10100000U, count, cb, &cb_flags),
                  hephaestus::hal::error::k_ok);
        EXPECT_LE(pl330.program_size(), 38U);
        EXPECT_TRUE(pl330.is_busy());

        // Trigger DMASEV0 IRQ completion.
        sim.bus.poke32(desc.base, 0x028U, 1U);
        EXPECT_TRUE(pl330.handle_irq_by_gic_id(desc.event0_gic_id));
        EXPECT_EQ(pl330.wait_for_completion(1000U, 100U), hephaestus::hal::error::k_ok);
        EXPECT_EQ(cb_flags, hephaestus::hal::k_dma_flag_complete);
        EXPECT_FALSE(pl330.is_busy());
    }

    // Verify nested loop opcodes for count = 65535 (255 * 256 + 255): DMALP lc1 (0x22) + DMALPEND
    // lc1 (0x3C).
    const auto& bytes = pl330.program_bytes();
    bool saw_lc1 = false;
    bool saw_lpend1 = false;
    for (std::size_t i = 0U; i < pl330.program_size(); ++i)
    {
        if (bytes[i] == 0x22U)
        {
            saw_lc1 = true;
        }
        if (bytes[i] == 0x3CU)
        {
            saw_lpend1 = true;
        }
    }
    EXPECT_TRUE(saw_lc1);
    EXPECT_TRUE(saw_lpend1);

    // Stop issues real PL330 DMAKILL instruction (byte0 = 0x01, debug_thread = 1).
    ASSERT_EQ(pl330.start_async(0x10000000U, 0x10100000U, 512U, nullptr, nullptr),
              hephaestus::hal::error::k_ok);
    sim.bus.poke32(desc.base, 0x100U, 0U); // CS0 returns to stopped after kill
    EXPECT_EQ(pl330.stop(), hephaestus::hal::error::k_ok);
    EXPECT_FALSE(pl330.is_busy());
    ASSERT_FALSE(dbg_inst0_log.empty());
    EXPECT_EQ(dbg_inst0_log.back(), (0x01U << 16U) | 0x1U);

    // Abort IRQ propagates k_dma_flag_error + FTR0 fault code.
    ASSERT_EQ(pl330.start_async(0x10000000U, 0x10100000U, 64U, nullptr, nullptr),
              hephaestus::hal::error::k_ok);
    sim.bus.poke32(desc.base, 0x040U, 0x10U);
    EXPECT_TRUE(pl330.handle_irq_by_gic_id(desc.abort_gic_id));
    EXPECT_EQ(pl330.wait_for_completion(1000U, 100U), hephaestus::hal::error::k_io);
    EXPECT_EQ(pl330.last_fault_status(), 0x10U);

    // Stuck DBGSTATUS=1 cannot be killed, so the buffer lease stays with the channel.
    sim.bus.poke32(desc.base, 0xD00U, 1U);
    EXPECT_EQ(pl330.start_async(0x10000000U, 0x10100000U, 16U, nullptr, nullptr),
              hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(pl330.start_async(0x10000000U, 0x10100000U, 16U, nullptr, nullptr),
              hephaestus::hal::error::k_device_owned);
    sim.bus.poke32(desc.base, 0xD00U, 0U);
    EXPECT_EQ(pl330.release_buffer(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(pl330.start_async(0x10000000U, 0x10100000U, 16U, nullptr, nullptr),
              hephaestus::hal::error::k_ok);
}

TEST(DmaDriverTest, Pl330FastPollingCompletesBeforeFirstCsPollAndRecoversAfterDmaKill)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_pl330_desc;
    sim.bus.add_window(desc.base, 0x1000U, "PL330");

    std::uint32_t last_inst0 = 0U;
    sim.bus.set_write_hook(desc.base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0xD08U)
                               {
                                   last_inst0 = val;
                               }
                               else if (off == 0x02CU) // INTCLR write-1-to-clear
                               {
                                   const std::uint32_t ris = sim.bus.peek32(desc.base, 0x024U);
                                   sim.bus.poke32(desc.base, 0x024U, ris & ~val);
                               }
                               else if (off == 0xD04U)
                               {
                                   const std::uint32_t op = (last_inst0 >> 16U) & 0xFFU;
                                   if (op ==
                                       0xA0U) // DMAGO finishes immediately before first CS0 poll
                                   {
                                       sim.bus.poke32(desc.base, 0x100U, 0U);
                                       sim.bus.poke32(desc.base, 0x024U, 1U); // INT_EVENT_RIS[0]
                                   }
                                   else if (op == 0x01U) // DMAKILL
                                   {
                                       sim.bus.poke32(desc.base, 0x100U, 0U);
                                   }
                               }
                           });

    hephaestus::drivers::pl330_dma pl330(desc, env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    ASSERT_EQ(pl330.init(cfg), hephaestus::hal::error::k_ok);

    // Even without GIC IRQ callback and with CS0 already stopped on the first poll,
    // INT_EVENT_RIS[0] must resolve completion instead of timing out!
    EXPECT_EQ(pl330.start_blocking(0x10000000U, 0x10100000U, 64U, nullptr, nullptr, 1000U, 50U),
              hephaestus::hal::error::k_ok);
    EXPECT_FALSE(pl330.is_busy());

    // Stop (DMAKILL) + subsequent blocking transfer must succeed cleanly.
    ASSERT_EQ(pl330.stop(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(pl330.start_blocking(0x10000000U, 0x10100000U, 256U, nullptr, nullptr, 1000U, 50U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(pl330.deinit(), hephaestus::hal::error::k_ok);
}

TEST(DmaDriverTest, Pl330StaleProgramCounterWhileStoppedIsNotCompletion)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_pl330_desc;
    sim.bus.add_window(desc.base, 0x1000U, "PL330");
    std::uint32_t inst0 = 0U;
    std::uint32_t inst1 = 0U;
    sim.bus.set_write_hook(desc.base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0xD08U)
                               {
                                   inst0 = val;
                               }
                               else if (off == 0xD0CU)
                               {
                                   inst1 = val;
                               }
                               else if (off == 0xD04U && ((inst0 >> 16U) & 0xFFU) == 0xA0U)
                               {
                                   sim.bus.poke32(desc.base, 0x100U, 0U);
                                   sim.bus.poke32(desc.base, 0x024U, 0U);
                                   sim.bus.poke32(desc.base, 0x20CU, inst1 + 4U);
                               }
                           });

    hephaestus::drivers::pl330_dma pl330(desc, env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    ASSERT_EQ(pl330.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(pl330.start_blocking(0x10000000U, 0x10100000U, 16U, nullptr, nullptr, 0U, 4U),
              hephaestus::hal::error::k_timed_out);
}

TEST(DmaDriverTest, Stm32h7DmamuxRoutesRequestsAndAllowsDma1MemoryCopy)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_dma_desc;
    sim.bus.add_window(desc.dma1_base, 0x100U, "H7DMA1");
    sim.bus.add_window(desc.dma2_base, 0x100U, "H7DMA2");
    sim.bus.add_window(desc.dmamux1_base, 0x80U, "DMAMUX1");

    hephaestus::drivers::stm32_dma_v2 dma(desc, env);
    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.dma1_base, 0x10U) & 0xFE000000U, 0U);

    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.dmamux_request = 0U;
    EXPECT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_invalid);

    cfg.stream = hephaestus::hal::dma_stream::stream3;
    cfg.dmamux_request = hephaestus::drivers::k_h7_dmamux_spi1_rx;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.dmamux1_base, 3U * 4U), hephaestus::drivers::k_h7_dmamux_spi1_rx);
    const std::uint32_t stream3_cr = 0x10U + (3U * 0x18U);
    EXPECT_EQ(sim.bus.peek32(desc.dma1_base, stream3_cr) & 0xFE000000U, 0U);

    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.clocks.is_enabled(
        hephaestus::drivers::clock_token_dma(hephaestus::hal::dma_controller::dma1)));
    EXPECT_TRUE(sim.clocks.is_enabled(
        hephaestus::drivers::clock_token_dma(hephaestus::hal::dma_controller::dma2)));
}

TEST(DmaDriverTest, Stm32h7MdmaIsAnIndependentSoftwareBlockCopy)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.bus.add_window(hephaestus::drivers::stm32h7_mdma::k_base, 0x80U, "MDMA");
    sim.bus.set_write_hook(hephaestus::drivers::stm32h7_mdma::k_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x4CU && (val & (1U << 16U)) != 0U)
                               {
                                   sim.bus.poke32(hephaestus::drivers::stm32h7_mdma::k_base, 0x40U,
                                                  1U << 1U);
                               }
                           });

    hephaestus::drivers::stm32h7_mdma mdma(env);
    std::array<std::uint8_t, 8U> src{};
    std::array<std::uint8_t, 8U> dst{};
    EXPECT_EQ(mdma.copy(0U, 0U, reinterpret_cast<std::uintptr_t>(dst.data()), 8U, 4U),
              hephaestus::hal::error::k_invalid);
    ASSERT_EQ(mdma.copy(0U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 8U, 4U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(hephaestus::drivers::stm32h7_mdma::k_base, 0x54U), 8U);
    EXPECT_EQ(sim.bus.peek32(hephaestus::drivers::stm32h7_mdma::k_base, 0x50U) & 0x0FU, 0x0AU);
    bool mdma_clean = false;
    bool mdma_invalidate = false;
    const auto src_addr = reinterpret_cast<std::uintptr_t>(src.data());
    const auto dst_addr = reinterpret_cast<std::uintptr_t>(dst.data());
    for (const auto& op : sim.cache.ops())
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean &&
            op.addr == src_addr && op.size == 8U)
        {
            mdma_clean = true;
        }
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == dst_addr && op.size == 8U)
        {
            mdma_invalidate = true;
        }
    }
    EXPECT_TRUE(mdma_clean);
    EXPECT_TRUE(mdma_invalidate);
    EXPECT_EQ(mdma.copy(16U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 8U, 4U),
              hephaestus::hal::error::k_invalid);
}

TEST(DmaDriverTest, Stm32h7MdmaClearsAStaleCompletionFlag)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.bus.add_window(hephaestus::drivers::stm32h7_mdma::k_base, 0x80U, "MDMA");
    std::uint32_t isr = 1U << 1U;
    sim.bus.set_read_hook(hephaestus::drivers::stm32h7_mdma::k_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          { return off == 0x40U ? isr : stored; });
    sim.bus.set_write_hook(hephaestus::drivers::stm32h7_mdma::k_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x44U)
                               {
                                   isr &= ~val;
                               }
                           });

    hephaestus::drivers::stm32h7_mdma mdma(env);
    std::array<std::uint8_t, 8U> src{};
    std::array<std::uint8_t, 8U> dst{};
    EXPECT_EQ(mdma.copy(0U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 8U, 4U),
              hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(isr & (1U << 1U), 0U);
}

TEST(DmaDriverTest, MdmaStuckEnableKeepsTheBufferUntilRelease)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.bus.add_window(hephaestus::drivers::stm32h7_mdma::k_base, 0x80U, "MDMA");
    bool stuck = true;
    sim.bus.set_read_hook(hephaestus::drivers::stm32h7_mdma::k_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          { return (off == 0x4CU && stuck) ? (stored | 1U) : stored; });

    hephaestus::drivers::stm32h7_mdma mdma(env);
    alignas(32) std::array<std::uint8_t, 32U> src{};
    alignas(32) std::array<std::uint8_t, 32U> dst{};
    EXPECT_EQ(mdma.copy(0U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 32U, 4U),
              hephaestus::hal::error::k_device_owned);
    EXPECT_TRUE(sim.cache.ops().empty());
    EXPECT_EQ(mdma.copy(0U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 32U, 4U),
              hephaestus::hal::error::k_device_owned);
    stuck = false;
    EXPECT_EQ(mdma.release(0U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(mdma.copy(0U, reinterpret_cast<std::uintptr_t>(src.data()),
                        reinterpret_cast<std::uintptr_t>(dst.data()), 32U, 4U),
              hephaestus::hal::error::k_timed_out);
}

TEST(DmaDriverTest, Stm32h7BdmaIsIndependentOfDmaAndMdma)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    std::uint32_t armed = 0U;
    std::uint32_t cpar = 0U;
    std::uint32_t cmar = 0U;
    sim.bus.set_write_hook(hephaestus::drivers::stm32h7_bdma::k_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x10U)
                               {
                                   cpar = val;
                               }
                               else if (off == 0x14U)
                               {
                                   cmar = val;
                               }
                               else if (off == 0x08U && (val & 1U) != 0U)
                               {
                                   armed = val;
                                   sim.bus.poke32(hephaestus::drivers::stm32h7_bdma::k_base, 0x00U,
                                                  1U << 1U);
                               }
                           });

    hephaestus::drivers::stm32h7_bdma bdma(env);
    constexpr std::uintptr_t k_src = 0x38000000U;
    constexpr std::uintptr_t k_dst = 0x38000020U;
    ASSERT_EQ(bdma.copy_m2m(0U, k_src, k_dst, 8U, 4U), hephaestus::hal::error::k_ok);
    EXPECT_NE(armed & (1U << 14U), 0U);
    EXPECT_NE(armed & (1U << 7U), 0U);
    EXPECT_NE(armed & (1U << 6U), 0U);
    EXPECT_EQ(cpar, static_cast<std::uint32_t>(k_dst));
    EXPECT_EQ(cmar, static_cast<std::uint32_t>(k_src));
    bool bdma_clean = false;
    bool bdma_invalidate = false;
    for (const auto& op : sim.cache.ops())
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean &&
            op.addr == k_src && op.size == 8U)
        {
            bdma_clean = true;
        }
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == k_dst && op.size == 8U)
        {
            bdma_invalidate = true;
        }
    }
    EXPECT_TRUE(bdma_clean);
    EXPECT_TRUE(bdma_invalidate);
    sim.cache.clear();
    ASSERT_EQ(
        bdma.arm(1U, hephaestus::drivers::k_bdma_req_spi6_rx, 0x40015400U, k_src, 4U, false, true),
        hephaestus::hal::error::k_ok);
    bool rx_invalidate = false;
    for (const auto& op : sim.cache.ops())
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == k_src && op.size == 4U)
        {
            rx_invalidate = true;
        }
    }
    EXPECT_TRUE(rx_invalidate);
    EXPECT_EQ(bdma.copy_m2m(0U, 0x24000000U, k_dst, 8U, 4U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(bdma.copy_m2m(8U, k_src, k_dst, 8U, 4U), hephaestus::hal::error::k_invalid);
}

TEST(DmaDriverTest, Stm32h7BdmaWaitsUntilEnableClears)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    std::uint32_t ccr_reads = 0U;
    bool count_after_clear = false;
    sim.bus.set_read_hook(hephaestus::drivers::stm32h7_bdma::k_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off != 0x08U)
                              {
                                  return stored;
                              }
                              ++ccr_reads;
                              return ccr_reads == 1U ? (stored | 1U) : (stored & ~1U);
                          });
    sim.bus.set_write_hook(hephaestus::drivers::stm32h7_bdma::k_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x0CU && ccr_reads >= 2U)
                               {
                                   count_after_clear = true;
                               }
                               if (off == 0x08U && (val & 1U) != 0U)
                               {
                                   sim.bus.poke32(hephaestus::drivers::stm32h7_bdma::k_base, 0x00U,
                                                  1U << 1U);
                               }
                           });

    hephaestus::drivers::stm32h7_bdma bdma(env);
    EXPECT_EQ(bdma.copy_m2m(0U, 0x38000000U, 0x38000020U, 8U, 4U), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(count_after_clear);
}

TEST(DmaDriverTest, PartialCacheLineIsRejectedBeforeMaintenance)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    sim.cache.set_maintenance_line_bytes(32U);
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    hephaestus::drivers::stm32h7_bdma bdma(env);
    EXPECT_EQ(bdma.copy_m2m(0U, 0x38000004U, 0x38000020U, 8U, 4U),
              hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(sim.cache.ops().empty());

    sim.bus.set_read_hook(hephaestus::drivers::stm32h7_bdma::k_base,
                          [](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x08U)
                              {
                                  return stored | 1U;
                              }
                              return stored;
                          });
    EXPECT_EQ(bdma.copy_m2m(0U, 0x38000000U, 0x38000020U, 32U, 4U),
              hephaestus::hal::error::k_device_owned);
    EXPECT_TRUE(sim.cache.ops().empty());
    EXPECT_EQ(bdma.copy_m2m(0U, 0x38000000U, 0x38000040U, 32U, 4U),
              hephaestus::hal::error::k_device_owned);
}

TEST(DmaDriverTest, BdmaStaleCompletionIsNotSuccessForTheNextCopy)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const std::uintptr_t base = hephaestus::drivers::stm32h7_bdma::k_base;
    sim.bus.add_window(base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U)
                               {
                                   sim.bus.poke32(base, 0x00U, 0U);
                               }
                           });
    sim.bus.set_read_hook(base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x08U)
                              {
                                  sim.bus.poke32(base, 0x00U, 1U << 1U);
                                  return stored & ~1U;
                              }
                              return stored;
                          });

    hephaestus::drivers::stm32h7_bdma bdma(env);
    EXPECT_EQ(bdma.copy_m2m(0U, 0x38000000U, 0x38000020U, 32U, 4U),
              hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(sim.bus.peek32(base, 0x0CU), 32U);
}

TEST(DmaDriverTest, CircularTerminalCountDoesNotReleaseTheBuffer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = true;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.peripheral_size = hephaestus::hal::dma_data_size::half_word;
    cfg.memory_size = hephaestus::hal::dma_data_size::half_word;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint16_t, 16U> samples{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(samples.data()), 16U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.poke32(desc.dma2_base, 0x04U, 1U << 5U);
    dma.handle_irq(1U, 4U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_error, 0U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_full, 0U);
    EXPECT_NE(sim.bus.peek32(desc.dma2_base, s4_cr) & 1U, 0U);
    bool saw_second_half = false;
    for (const auto& op : sim.cache.ops())
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.addr == reinterpret_cast<std::uintptr_t>(samples.data()) + 16U && op.size == 16U)
        {
            saw_second_half = true;
        }
    }
    EXPECT_TRUE(saw_second_half);
}

TEST(DmaDriverTest, DeinitKeepsTheStreamUntilEnableClears)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::core::ownership_table<16U> owners(sim.irq_guard);
    hephaestus::drivers::stm32_dma_v2 dma(desc, env, &owners, 1U);
    hephaestus::drivers::stm32_dma_v2 other(desc, env, &owners, 2U);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    cfg.half_transfer_interrupt = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 32U> buffer{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(buffer.data()), 32U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);

    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.clock.set_step_per_query(100000U);
    sim.bus.set_register_rule(desc.dma2_base, s4_cr, {1U, 1U, 0U, 0U});
    EXPECT_EQ(dma.deinit_stream(cfg.controller, cfg.stream),
              hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(other.init_stream(cfg), hephaestus::hal::error::k_busy);
    EXPECT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(other.init_stream(cfg), hephaestus::hal::error::k_busy);

    sim.bus.poke32(desc.dma2_base, 0x04U, 1U << 4U);
    dma.handle_irq(1U, 4U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_half, 0U);
    bool saw_original = false;
    for (const auto& op : sim.cache.ops())
    {
        if (op.addr == reinterpret_cast<std::uintptr_t>(buffer.data()))
        {
            saw_original = true;
        }
    }
    EXPECT_TRUE(saw_original);

    sim.bus.set_register_rule(desc.dma2_base, s4_cr, {0U, 0U, 0U, 0U});
    sim.clock.set_step_per_query(1U);
    EXPECT_EQ(dma.release_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);
    EXPECT_EQ(dma.deinit_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);
    EXPECT_EQ(other.init_stream(cfg), hephaestus::hal::error::k_ok);
}

TEST(DmaDriverTest, StartFaultAfterEachActivationObservesTheEngine)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 32U> buffer{};
    const auto mem = reinterpret_cast<std::uintptr_t>(buffer.data());
    sim.bus.clear_trace();
    ASSERT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr),
        hephaestus::hal::error::k_ok);
    const std::size_t steps = sim.bus.trace().size();
    ASSERT_GE(steps, 4U);
    ASSERT_EQ(dma.stop_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);

    for (std::size_t step = 0U; step < steps; ++step)
    {
        sim.bus.clear_bus_fault();
        sim.bus.inject_bus_fault_after(step);
        const std::int32_t rc =
            dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr);
        EXPECT_NE(rc, hephaestus::hal::error::k_ok) << "step " << step;
        if (rc == hephaestus::hal::error::k_io)
        {
            EXPECT_FALSE(dma.is_busy(cfg.controller, cfg.stream)) << "step " << step;
        }
        else
        {
            EXPECT_EQ(rc, hephaestus::hal::error::k_device_owned) << "step " << step;
            sim.bus.poke32(desc.dma2_base, 0x10U + (4U * 0x18U), 0U);
            EXPECT_EQ(dma.release_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok)
                << "step " << step;
        }
        EXPECT_EQ(
            dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr),
            hephaestus::hal::error::k_ok)
            << "step " << step;
        EXPECT_EQ(dma.stop_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);
    }
}

TEST(DmaDriverTest, StartFaultWithStuckEnableRetainsTheBuffer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::core::ownership_table<16U> owners(sim.irq_guard);
    hephaestus::drivers::stm32_dma_v2 dma(desc, env, &owners, 1U);
    hephaestus::drivers::stm32_dma_v2 other(desc, env, &owners, 2U);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 32U> buffer{};
    const auto mem = reinterpret_cast<std::uintptr_t>(buffer.data());
    sim.bus.clear_trace();
    ASSERT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr),
        hephaestus::hal::error::k_ok);
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    std::size_t en_index = 0U;
    const auto trace = sim.bus.trace();
    for (std::size_t i = 0U; i < trace.size(); ++i)
    {
        if (trace[i].is_write && trace[i].offset == s4_cr && (trace[i].value & 1U) != 0U)
        {
            en_index = i;
        }
    }
    ASSERT_EQ(dma.stop_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);

    sim.bus.set_write_hook(desc.dma2_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           { reg_word = (off == s4_cr) ? (val | 1U) : val; });
    sim.clock.set_step_per_query(100000U);
    sim.bus.inject_bus_fault_after(en_index);
    EXPECT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr),
        hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x40013000U, mem, 32U, nullptr, nullptr),
        hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(other.init_stream(cfg), hephaestus::hal::error::k_busy);

    sim.bus.set_write_hook(desc.dma2_base, nullptr);
    sim.bus.poke32(desc.dma2_base, s4_cr, 0U);
    sim.clock.set_step_per_query(1U);
    EXPECT_EQ(dma.release_stream(cfg.controller, cfg.stream), hephaestus::hal::error::k_ok);
    EXPECT_EQ(
        dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U, mem, 32U, nullptr, nullptr),
        hephaestus::hal::error::k_ok);
}

TEST(DmaDriverTest, CircularHalvesMustOwnTheirCacheLines)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    sim.cache.set_maintenance_line_bytes(32U);
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = true;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 96U> odd_halves{};
    EXPECT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(odd_halves.data()), 96U, nullptr,
                                 nullptr),
              hephaestus::hal::error::k_invalid);
    EXPECT_FALSE(dma.is_busy(cfg.controller, cfg.stream));
    EXPECT_TRUE(sim.cache.ops().empty());

    sim.cache.set_maintenance_line_bytes(1U);
    alignas(32) std::array<std::uint8_t, 64U> odd_count{};
    EXPECT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(odd_count.data()), 3U, nullptr,
                                 nullptr),
              hephaestus::hal::error::k_invalid);
    EXPECT_FALSE(dma.is_busy(cfg.controller, cfg.stream));
    sim.cache.set_maintenance_line_bytes(32U);

    alignas(32) std::array<std::uint8_t, 64U> samples{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(samples.data()), 64U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(cb_flags, 0U);

    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.poke32(desc.dma2_base, 0x04U, (1U << 4U) | (1U << 5U));
    dma.handle_irq(1U, 4U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_half, 0U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_full, 0U);
    EXPECT_NE(sim.bus.peek32(desc.dma2_base, s4_cr) & 1U, 0U);

    bool saw_first = false;
    bool saw_second = false;
    const auto base = reinterpret_cast<std::uintptr_t>(samples.data());
    for (const auto& op : sim.cache.ops())
    {
        if (op.type != hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate)
        {
            continue;
        }
        if (op.addr == base && op.size == 32U)
        {
            saw_first = true;
        }
        if (op.addr == base + 32U && op.size == 32U)
        {
            saw_second = true;
        }
    }
    EXPECT_TRUE(saw_first);
    EXPECT_TRUE(saw_second);
}

TEST(DmaDriverTest, Pl330DeinitKeepsOwnershipUntilTheChannelStops)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_pl330_desc;
    sim.bus.add_window(desc.base, 0x1000U, "PL330");
    hephaestus::core::ownership_table<1U> owners(sim.irq_guard);
    hephaestus::drivers::pl330_dma dma(desc, env, &owners, 1U);
    hephaestus::drivers::pl330_dma other(desc, env, &owners, 2U);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma1;
    cfg.stream = hephaestus::hal::dma_stream::stream0;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_memory;
    ASSERT_EQ(dma.init(cfg), hephaestus::hal::error::k_ok);

    sim.bus.poke32(desc.base, 0x100U, 1U);
    sim.clock.set_step_per_query(100000U);
    EXPECT_EQ(dma.deinit(), hephaestus::hal::error::k_device_owned);
    EXPECT_EQ(other.init(cfg), hephaestus::hal::error::k_busy);

    sim.bus.poke32(desc.base, 0x100U, 0U);
    sim.clock.set_step_per_query(1U);
    EXPECT_EQ(dma.stop(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(dma.deinit(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(other.init(cfg), hephaestus::hal::error::k_ok);
}

TEST(DmaDriverTest, CircularMemoryToPeriphDoesNotPublishCompleteWhileEnabled)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = true;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_periph;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 32U> payload{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40011004U,
                                 reinterpret_cast<std::uintptr_t>(payload.data()), 32U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    const std::size_t ops_before = sim.cache.ops().size();
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.poke32(desc.dma2_base, 0x04U, 1U << 5U);
    dma.handle_irq(1U, 4U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_full, 0U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_held, 0U);
    EXPECT_NE(sim.bus.peek32(desc.dma2_base, s4_cr) & 1U, 0U);
    for (std::size_t i = ops_before; i < sim.cache.ops().size(); ++i)
    {
        EXPECT_NE(sim.cache.ops()[i].type,
                  hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);
    }
}

TEST(DmaDriverTest, OneShotMemoryToPeriphPublishesCompleteOnlyAfterEnableClears)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.direction = hephaestus::hal::dma_direction::memory_to_periph;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint8_t, 16U> payload{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40011004U,
                                 reinterpret_cast<std::uintptr_t>(payload.data()), 16U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.poke32(desc.dma2_base, 0x04U, 1U << 5U);
    dma.handle_irq(1U, 4U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);

    cb_flags = 0U;
    sim.bus.poke32(desc.dma2_base, s4_cr, sim.bus.peek32(desc.dma2_base, s4_cr) & ~1U);
    sim.bus.poke32(desc.dma2_base, 0x04U, 1U << 5U);
    const std::size_t ops_before = sim.cache.ops().size();
    dma.handle_irq(1U, 4U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_full, 0U);
    for (std::size_t i = ops_before; i < sim.cache.ops().size(); ++i)
    {
        EXPECT_NE(sim.cache.ops()[i].type,
                  hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);
    }
}

TEST(DmaDriverTest, ErrorWithStuckEnableDoesNotPublishOwnership)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = true;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint16_t, 16U> samples{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(samples.data()), 16U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    sim.bus.set_register_rule(desc.dma2_base, s4_cr, {1U, 1U, 0U, 0U});
    sim.clock.set_step_per_query(100000U);
    sim.bus.poke32(desc.dma2_base, 0x04U, (1U << 3U) | (1U << 4U) | (1U << 5U));
    dma.handle_irq(1U, 4U);
    EXPECT_EQ(cb_flags, hephaestus::hal::k_dma_flag_held);
    EXPECT_NE(sim.bus.peek32(desc.dma2_base, s4_cr) & 1U, 0U);
}

TEST(DmaDriverTest, ErrorAndCompleteAfterQuiescencePublishesBoth)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_dma_desc;
    sim.bus.add_window(desc.dma2_base, 0x100U, "DMA2");
    hephaestus::drivers::stm32_dma_v2 dma(desc, env);

    hephaestus::hal::dma_config cfg{};
    cfg.controller = hephaestus::hal::dma_controller::dma2;
    cfg.stream = hephaestus::hal::dma_stream::stream4;
    cfg.channel = hephaestus::hal::dma_channel::channel3;
    cfg.circular = true;
    cfg.direction = hephaestus::hal::dma_direction::periph_to_memory;
    cfg.memory_increment = true;
    ASSERT_EQ(dma.init_stream(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint16_t, 16U> samples{};
    std::uint8_t cb_flags = 0U;
    auto cb = [](void* arg, std::uint8_t flags) { *static_cast<std::uint8_t*>(arg) |= flags; };
    ASSERT_EQ(dma.start_transfer(cfg.controller, cfg.stream, 0x40012000U,
                                 reinterpret_cast<std::uintptr_t>(samples.data()), 16U, cb,
                                 &cb_flags),
              hephaestus::hal::error::k_ok);
    sim.bus.poke32(desc.dma2_base, 0x04U, (1U << 3U) | (1U << 5U));
    dma.handle_irq(1U, 4U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_complete, 0U);
    EXPECT_NE(cb_flags & hephaestus::hal::k_dma_flag_error, 0U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_full, 0U);
    EXPECT_EQ(cb_flags & hephaestus::hal::k_dma_flag_held, 0U);
    const std::uint32_t s4_cr = 0x10U + (4U * 0x18U);
    EXPECT_EQ(sim.bus.peek32(desc.dma2_base, s4_cr) & 1U, 0U);
}

} // namespace
