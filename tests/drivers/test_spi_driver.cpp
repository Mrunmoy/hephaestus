// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/spi_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace
{

TEST(SpiDriverTest, Stm32PolledClosingSequenceAndTimeoutRecovery)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_spi_desc;
    const std::uintptr_t base1 = desc.instances[0].base;
    sim.bus.add_window(base1, 0x30U, "SPI1");

    std::vector<std::uint8_t> tx_seen;
    std::vector<std::uint8_t> rx_feed = {0xA1U, 0xB2U, 0xC3U};
    std::size_t rx_pos = 0U;
    sim.bus.set_write_hook(base1,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x0CU)
                               {
                                   tx_seen.push_back(static_cast<std::uint8_t>(val & 0xFFU));
                               }
                           });
    sim.bus.set_read_hook(base1,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x0CU && rx_pos < rx_feed.size())
                              {
                                  return rx_feed[rx_pos++];
                              }
                              return stored;
                          });

    hephaestus::drivers::stm32_spi spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.mode = hephaestus::hal::spi_mode::mode3;
    cfg.prescaler = hephaestus::hal::spi_baud_prescaler::div16;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    const std::uint32_t cr1 = sim.bus.peek32(base1, 0x00U);
    EXPECT_NE(cr1 & (1U << 6U), 0U); // SPE
    EXPECT_NE(cr1 & (1U << 2U), 0U); // MSTR
    EXPECT_EQ(cr1 & 0x3U, 0x3U);     // CPOL|CPHA

    // SR: TXE=1, RXNE=1, BSY=0.
    sim.bus.poke32(base1, 0x08U, (1U << 1U) | (1U << 0U));
    const std::array<std::uint8_t, 3U> tx{0x11U, 0x22U, 0x33U};
    std::array<std::uint8_t, 3U> rx{};
    ASSERT_EQ(spi.transfer(cfg.id, tx.data(), rx.data(), tx.size(), 1000U, 100U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(tx_seen, (std::vector<std::uint8_t>{0x11U, 0x22U, 0x33U}));
    EXPECT_EQ(rx, (std::array<std::uint8_t, 3U>{0xA1U, 0xB2U, 0xC3U}));

    // Stuck BSY=1 times out instead of infinite spin (ES0182 §2.12.1).
    sim.bus.poke32(base1, 0x08U, (1U << 1U) | (1U << 0U) | (1U << 7U));
    std::uint8_t dummy = 0U;
    EXPECT_EQ(spi.transfer(cfg.id, tx.data(), &dummy, 1U, 10U, 5U),
              hephaestus::hal::error::k_timed_out);
}

TEST(SpiDriverTest, Stm32SupportsAllThreeInstancesForDmaAndRejectsLengthOverflow)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& dma_desc = hephaestus::drivers::k_stm32f407_dma_desc;
    const auto& spi_desc = hephaestus::drivers::k_stm32f407_spi_desc;
    sim.bus.add_window(dma_desc.dma1_base, 0x100U, "DMA1");
    sim.bus.add_window(dma_desc.dma2_base, 0x100U, "DMA2");
    sim.bus.add_window(spi_desc.instances[0].base, 0x30U, "SPI1");
    sim.bus.add_window(spi_desc.instances[1].base, 0x30U, "SPI2");
    sim.bus.add_window(spi_desc.instances[2].base, 0x30U, "SPI3");

    hephaestus::drivers::stm32_dma_v2 dma(dma_desc, env);
    hephaestus::drivers::stm32_spi spi(spi_desc, env, &dma);

    for (const auto id : {hephaestus::hal::spi_id::spi1, hephaestus::hal::spi_id::spi2,
                          hephaestus::hal::spi_id::spi3})
    {
        hephaestus::hal::spi_config cfg{};
        cfg.id = id;
        ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    }

    // DRV-06: length > 65535 must return k_invalid instead of silent uint16_t truncation!
    std::array<std::uint8_t, 4U> tx{1U, 2U, 3U, 4U};
    std::array<std::uint8_t, 4U> rx{};
    EXPECT_EQ(spi.transfer_dma(hephaestus::hal::spi_id::spi2, tx.data(), rx.data(), 70000U, 100U),
              hephaestus::hal::error::k_invalid);

    // Verify SPI2 DMA completes cleanly using DMA1 streams 3 & 4 when EN clears and SPI !BSY.
    const std::uintptr_t spi2_base = spi_desc.instances[1].base;
    sim.bus.poke32(spi2_base, 0x08U, 1U << 1U); // TXE=1, BSY=0
    sim.bus.set_write_hook(
        spi2_base,
        [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
        {
            reg_word = val;
            if (off == 0x04U && (val & 0x3U) == 0x3U) // RXDMAEN|TXDMAEN armed
            {
                // Simulate hardware DMA completion clearing EN on DMA1 S3 & S4.
                const std::uintptr_t s3_cr = 0x10U + 3U * 0x18U;
                const std::uintptr_t s4_cr = 0x10U + 4U * 0x18U;
                sim.bus.poke32(dma_desc.dma1_base, static_cast<std::uint32_t>(s3_cr), 0U);
                sim.bus.poke32(dma_desc.dma1_base, static_cast<std::uint32_t>(s4_cr), 0U);
            }
        });

    EXPECT_EQ(spi.transfer_dma(hephaestus::hal::spi_id::spi2, tx.data(), rx.data(), tx.size(), 50U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(spi2_base, 0x04U) & 0x3U, 0U);
    EXPECT_GE(sim.cache.ops().size(), 2U);

    // Timeout disables DMAEN cleanly on SPI3.
    const std::uintptr_t spi3_base = spi_desc.instances[2].base;
    sim.bus.poke32(spi3_base, 0x08U, 1U << 7U); // BSY stuck
    EXPECT_EQ(spi.transfer_dma(hephaestus::hal::spi_id::spi3, tx.data(), rx.data(), tx.size(), 5U),
              hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(sim.bus.peek32(spi3_base, 0x04U) & 0x3U, 0U);
}

// Regression (NUCLEO-F746ZG, D-cache on): a half-duplex DMA transfer points the idle stream at a
// one-byte dummy with no memory increment. stm32_dma_v2 sized its cache-ownership check as
// count x element from that address and refused every such transfer with k_invalid. A fixed
// memory address owns one element, and the driver's dummies must own whole cache lines.
TEST(SpiDriverTest, Stm32F746HalfDuplexDmaWithDcacheUsesLineOwnedDummies)
{
    hephaestus::sim::sim_environment sim;
    sim.cache.set_maintenance_line_bytes(32U);
    auto env = sim.as_env();
    const auto& dma_desc = hephaestus::drivers::k_stm32f746_dma_desc;
    const auto& spi_desc = hephaestus::drivers::k_stm32f746_spi_desc;
    sim.bus.add_window(dma_desc.dma1_base, 0x100U, "DMA1");
    sim.bus.add_window(dma_desc.dma2_base, 0x100U, "DMA2");
    const auto& inst = spi_desc.instances[1];
    sim.bus.add_window(inst.base, 0x30U, "SPI2");
    hephaestus::drivers::stm32_dma_v2 dma(dma_desc, env);
    hephaestus::drivers::stm32_spi spi(spi_desc, env, &dma);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi2;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    const std::uintptr_t ctrl_base = (inst.dma_ctrl == hephaestus::hal::dma_controller::dma1)
                                         ? dma_desc.dma1_base
                                         : dma_desc.dma2_base;
    sim.bus.poke32(inst.base, 0x08U, 1U << 1U); // TXE=1, BSY=0
    sim.bus.set_write_hook(inst.base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U && (val & 0x3U) == 0x3U)
                               {
                                   for (auto stream : {inst.rx_stream, inst.tx_stream})
                                   {
                                       const auto cr = static_cast<std::uint32_t>(
                                           0x10U + static_cast<std::uint32_t>(stream) * 0x18U);
                                       sim.bus.poke32(ctrl_base, cr, 0U);
                                   }
                               }
                           });

    alignas(32) std::array<std::uint8_t, 32U> buf{};
    const auto buf_addr = reinterpret_cast<std::uintptr_t>(buf.data());
    for (const bool rx_only : {true, false})
    {
        sim.cache.clear();
        const std::int32_t rc =
            rx_only ? spi.transfer_dma(cfg.id, nullptr, buf.data(), buf.size(), 50U)
                    : spi.transfer_dma(cfg.id, buf.data(), nullptr, buf.size(), 50U);
        EXPECT_EQ(rc, hephaestus::hal::error::k_ok) << (rx_only ? "rx-only" : "tx-only");
        for (const auto& op : sim.cache.ops())
        {
            using kind = hephaestus::sim::sim_dma_cache_ops::cache_op::kind;
            if (op.type == kind::clean || op.type == kind::invalidate)
            {
                EXPECT_EQ(op.addr % 32U, 0U);
                EXPECT_EQ(op.size % 32U, 0U);
                if (op.addr != buf_addr)
                {
                    EXPECT_EQ(op.size, 32U); // the dummy: exactly its own line
                }
            }
        }
    }
}

TEST(SpiDriverTest, Stm32AsyncContentionAndSlaveIsr)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_spi_desc;
    const std::uintptr_t base1 = desc.instances[0].base;
    sim.bus.add_window(base1, 0x30U, "SPI1");

    hephaestus::drivers::stm32_spi spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    std::uint32_t done_calls = 0U;
    auto cb = [](void* arg) { ++(*static_cast<std::uint32_t*>(arg)); };
    const std::array<std::uint8_t, 2U> tx{0xAAU, 0x55U};
    std::array<std::uint8_t, 2U> rx{};

    ASSERT_EQ(spi.transfer_async(cfg.id, tx.data(), rx.data(), tx.size(), cb, &done_calls),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(spi.transfer_async(cfg.id, tx.data(), rx.data(), tx.size(), cb, &done_calls),
              hephaestus::hal::error::k_busy);

    sim.bus.poke32(base1, 0x08U, (1U << 1U) | (1U << 0U));
    sim.bus.poke32(base1, 0x0CU, 0x11U);
    spi.handle_irq(0U);
    sim.bus.poke32(base1, 0x0CU, 0x22U);
    spi.handle_irq(0U);
    EXPECT_EQ(done_calls, 1U);
    EXPECT_EQ(rx[0], 0x11U);
    EXPECT_EQ(rx[1], 0x22U);

    // Slave mode RX callback + TX preload.
    cfg.master = false;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    std::uint8_t slave_rx = 0U;
    auto scb = [](void* arg, std::uint8_t b) { *static_cast<std::uint8_t*>(arg) = b; };
    ASSERT_EQ(spi.slave_rx_interrupt_enable(cfg.id, scb, &slave_rx), hephaestus::hal::error::k_ok);
    EXPECT_EQ(spi.slave_set_tx_byte(cfg.id, 0x5AU), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base1, 0x0CU), 0x5AU);
    sim.bus.poke32(base1, 0x08U, 1U << 0U);
    sim.bus.poke32(base1, 0x0CU, 0x7EU);
    spi.handle_irq(0U);
    EXPECT_EQ(slave_rx, 0x7EU);
    EXPECT_EQ(spi.slave_rx_interrupt_disable(cfg.id), hephaestus::hal::error::k_ok);
}

TEST(SpiDriverTest, CadenceSpiBoardHookSeparationAndPolledAsync)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_spi_desc;
    const std::uintptr_t base0 = desc.instances[0].base;
    sim.bus.add_window(base0, 0x40U, "PS_SPI0");

    struct test_hooks final : hephaestus::drivers::cadence_spi_board_hooks
    {
        std::uint32_t clk_prep{0U};
        std::uint32_t cs_sel{0U};
        std::uint32_t cs_rel{0U};
        void prepare_clock_and_reset(std::uint8_t) noexcept override
        {
            ++clk_prep;
        }
        void select_cs_before_transfer(std::uint8_t) noexcept override
        {
            ++cs_sel;
        }
        void release_cs_after_transfer(std::uint8_t) noexcept override
        {
            ++cs_rel;
        }
    } hooks;

    hephaestus::drivers::cadence_spi spi(desc, env, &hooks);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.bit_order = hephaestus::hal::spi_bit_order::lsb_first;
    EXPECT_EQ(spi.init(cfg), hephaestus::hal::error::k_no_sys);

    cfg.bit_order = hephaestus::hal::spi_bit_order::msb_first;
    cfg.data_size = hephaestus::hal::spi_data_size::bits16;
    EXPECT_EQ(spi.init(cfg), hephaestus::hal::error::k_no_sys);

    cfg.data_size = hephaestus::hal::spi_data_size::bits8;
    cfg.prescaler = hephaestus::hal::spi_baud_prescaler::div2; // 000 invalid on Cadence -> clamped
                                                               // to div4 (001)
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(hooks.clk_prep, 1U);
    EXPECT_EQ((sim.bus.peek32(base0, 0x00U) >> 3U) & 0x7U, 1U);

    // Hook writes into TX_DATA (0x1C) trigger RXNE (bit 4) + RX_DATA (0x20) echo.
    std::uint8_t last_tx = 0U;
    bool saw_ss0 = false;
    sim.bus.poke32(base0, 0x04U, 1U << 2U); // TXNF=1
    sim.bus.set_write_hook(base0,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x00U && ((val >> 10U) & 0xFU) == 0xEU)
                               {
                                   saw_ss0 = true;
                               }
                               if (off == 0x1CU)
                               {
                                   last_tx = static_cast<std::uint8_t>(val ^ 0xFFU);
                                   sim.bus.poke32(base0, 0x20U, last_tx);
                                   sim.bus.poke32(base0, 0x04U, (1U << 2U) | (1U << 4U));
                               }
                           });

    const std::uint8_t got = spi.transfer_byte(cfg.id, 0x3CU);
    EXPECT_EQ(got, 0xC3U);
    EXPECT_EQ(hooks.cs_sel, 1U);
    EXPECT_EQ(hooks.cs_rel, 1U);
    EXPECT_TRUE(saw_ss0);

    // DMA on Zynq SPI explicitly returns k_no_sys.
    std::uint8_t b = 0U;
    EXPECT_EQ(spi.transfer_dma(cfg.id, &b, &b, 1U, 10U), hephaestus::hal::error::k_no_sys);
}

TEST(SpiDriverTest, Stm32h7CfgMapLoopbackAndHonestLimits)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7SPI1");

    std::size_t tx_frames = 0U;
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U)
                               {
                                   ++tx_frames;
                                   sim.bus.poke32(base, 0x30U, val & 0xFFU);
                                   // TXP stays set; RXP and EOT model a completed master frame
                                   // (RM0433 §50.4.10).
                                   sim.bus.poke32(base, 0x14U,
                                                  (1U << 1U) | (1U << 0U) | (1U << 3U));
                               }
                           });
    sim.bus.poke32(base, 0x14U, 1U << 1U);

    hephaestus::drivers::stm32_spi_h7 spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.mode = hephaestus::hal::spi_mode::mode0;
    cfg.prescaler = hephaestus::hal::spi_baud_prescaler::div8;
    cfg.master = true;
    cfg.software_nss = false;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, 0x0CU) & (1U << 26U), 0U);
    EXPECT_NE(sim.bus.peek32(base, 0x0CU) & (1U << 29U), 0U);

    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    const std::uint32_t cfg1 = sim.bus.peek32(base, 0x08U);
    const std::uint32_t cfg2 = sim.bus.peek32(base, 0x0CU);
    EXPECT_EQ(cfg1 & 0x1FU, 7U);
    EXPECT_EQ(cfg1 >> 28U, 2U);
    EXPECT_NE(cfg2 & (1U << 22U), 0U);
    EXPECT_NE(cfg2 & (1U << 26U), 0U);

    const std::array<std::uint8_t, 4U> tx{0x10U, 0x20U, 0x30U, 0x40U};
    std::array<std::uint8_t, 4U> rx{};
    ASSERT_EQ(spi.transfer(cfg.id, tx.data(), rx.data(), tx.size()), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rx, tx);
    EXPECT_EQ(tx_frames, 4U);

    std::uint8_t one = 0U;
    EXPECT_EQ(spi.transfer(cfg.id, tx.data(), &one, 0U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(spi.transfer_dma(cfg.id, tx.data(), rx.data(), tx.size(), 10U),
              hephaestus::hal::error::k_no_sys);

    cfg.data_size = hephaestus::hal::spi_data_size::bits16;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(spi.transfer(cfg.id, tx.data(), rx.data(), 1U), hephaestus::hal::error::k_invalid);
}

TEST(SpiDriverTest, Stm32h7TenThousandFrameStress)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7SPI1");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U)
                               {
                                   sim.bus.poke32(base, 0x30U, val & 0xFFU);
                                   sim.bus.poke32(base, 0x14U,
                                                  (1U << 1U) | (1U << 0U) | (1U << 3U));
                               }
                           });
    sim.bus.poke32(base, 0x14U, 1U << 1U);

    hephaestus::drivers::stm32_spi_h7 spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.prescaler = hephaestus::hal::spi_baud_prescaler::div2;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    std::array<std::uint8_t, 64U> tx{};
    std::array<std::uint8_t, 64U> rx{};
    for (std::size_t i = 0U; i < tx.size(); ++i)
    {
        tx[i] = static_cast<std::uint8_t>(i);
    }
    for (std::uint32_t n = 0U; n < 10000U; ++n)
    {
        tx[0] = static_cast<std::uint8_t>(n);
        ASSERT_EQ(spi.transfer(cfg.id, tx.data(), rx.data(), 1U, 8U), hephaestus::hal::error::k_ok);
        ASSERT_EQ(rx[0], tx[0]);
    }
}

TEST(SpiDriverTest, Stm32h7TwoSecondRegisterSimSoak)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7SPI1");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U)
                               {
                                   sim.bus.poke32(base, 0x30U, val & 0xFFU);
                                   sim.bus.poke32(base, 0x14U,
                                                  (1U << 1U) | (1U << 0U) | (1U << 3U));
                               }
                           });
    sim.bus.poke32(base, 0x14U, 1U << 1U);

    hephaestus::drivers::stm32_spi_h7 spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.prescaler = hephaestus::hal::spi_baud_prescaler::div2;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    std::uint8_t tx = 0U;
    std::uint8_t rx = 0U;
    const auto started = std::chrono::steady_clock::now();
    std::uint32_t frames = 0U;
    while (std::chrono::steady_clock::now() - started < std::chrono::seconds(2))
    {
        for (std::uint32_t burst = 0U; burst < 1000U; ++burst)
        {
            tx = static_cast<std::uint8_t>(frames + burst);
            ASSERT_EQ(spi.transfer(cfg.id, &tx, &rx, 1U, 8U), hephaestus::hal::error::k_ok);
            ASSERT_EQ(rx, tx);
        }
        frames += 1000U;
        if (frames >= 5000000U)
        {
            break;
        }
    }
    const auto elapsed = std::chrono::steady_clock::now() - started;
    EXPECT_GE(frames, 10000U);
    EXPECT_GE(elapsed, std::chrono::milliseconds(1500));
}

TEST(SpiDriverTest, Stm32h7AsyncDmaSlaveAndSpi4ThroughSpi6)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7SPI1");
    sim.bus.add_window(0x40020400U, 0x100U, "DMA2");
    sim.bus.add_window(0x40020800U, 0x80U, "DMAMUX");
    sim.bus.add_window(desc.instances[3].base, 0x40U, "H7SPI4");
    sim.bus.add_window(desc.instances[5].base, 0x40U, "H7SPI6");

    std::uint8_t tx_count = 0U;
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U)
                               {
                                   ++tx_count;
                                   sim.bus.poke32(base, 0x30U, val & 0xFFU);
                                   std::uint32_t sr = (1U << 1U) | (1U << 0U);
                                   if (tx_count >= 2U)
                                   {
                                       sr |= 1U << 3U;
                                   }
                                   sim.bus.poke32(base, 0x14U, sr);
                               }
                               if (off == 0x00U && (val & (1U << 9U)) != 0U)
                               {
                                   sim.bus.poke32(0x40020400U, 0x10U, 0U);
                                   sim.bus.poke32(0x40020400U, 0x10U + 3U * 0x18U, 0U);
                                   sim.bus.poke32(base, 0x14U, (1U << 1U) | (1U << 3U));
                               }
                           });
    sim.bus.poke32(base, 0x14U, 1U << 1U);

    hephaestus::drivers::stm32_dma_v2 dma(hephaestus::drivers::k_stm32h743_dma_desc, env);
    hephaestus::drivers::stm32_spi_h7 spi(desc, env, &dma);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    const std::array<std::uint8_t, 2U> tx{0xA1U, 0xB2U};
    std::array<std::uint8_t, 2U> rx{};
    bool done = false;
    ASSERT_EQ(spi.transfer_async(
                  cfg.id, tx.data(), rx.data(), tx.size(),
                  [](void* arg) { *static_cast<bool*>(arg) = true; }, &done),
              hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(base, 0x10U) & ((1U << 0U) | (1U << 1U) | (1U << 3U)), 0U);
    for (int n = 0; n < 6 && !done; ++n)
    {
        spi.handle_irq(0U);
    }
    EXPECT_TRUE(done);
    EXPECT_EQ(rx, tx);
    EXPECT_EQ(spi.last_async_status(cfg.id), hephaestus::hal::error::k_ok);

    std::array<std::uint8_t, 4U> dma_tx{1U, 2U, 3U, 4U};
    std::array<std::uint8_t, 4U> dma_rx{};
    ASSERT_EQ(spi.transfer_dma(cfg.id, dma_tx.data(), dma_rx.data(), dma_tx.size(), 20U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0x40020800U, (8U + 0U) * 4U) & 0x7FU,
              hephaestus::drivers::k_h7_dmamux_spi1_rx);

    cfg.id = hephaestus::hal::spi_id::spi4;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(desc.instances[3].base, 0x0CU) & (1U << 22U), 0U);

    cfg.id = hephaestus::hal::spi_id::spi6;
    cfg.master = false;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(spi.transfer_dma(cfg.id, dma_tx.data(), dma_rx.data(), dma_tx.size(), 4U),
              hephaestus::hal::error::k_no_sys);

    std::uint8_t slave_byte = 0U;
    ASSERT_EQ(spi.slave_rx_interrupt_enable(
                  cfg.id,
                  [](void* arg, std::uint8_t byte) { *static_cast<std::uint8_t*>(arg) = byte; },
                  &slave_byte),
              hephaestus::hal::error::k_ok);
    sim.bus.poke32(desc.instances[5].base, 0x30U, 0x5AU);
    sim.bus.poke32(desc.instances[5].base, 0x14U, 1U << 0U);
    spi.handle_irq(5U);
    EXPECT_EQ(slave_byte, 0x5AU);
    EXPECT_EQ(spi.slave_set_tx_byte(cfg.id, 0x11U), hephaestus::hal::error::k_ok);
}

TEST(SpiDriverTest, Stm32h7WorkloadProfiles)
{
    const char* seconds_env = std::getenv("HEPHAESTUS_WORKLOAD_SECONDS");
    const int requested = (seconds_env != nullptr) ? std::atoi(seconds_env) : 0;
    const auto budget =
        (requested > 0) ? std::chrono::seconds(requested) : std::chrono::milliseconds(20);

    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.add_window(base, 0x40U, "H7SPI1");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x20U)
                               {
                                   sim.bus.poke32(base, 0x30U, val & 0xFFU);
                                   sim.bus.poke32(base, 0x14U,
                                                  (1U << 1U) | (1U << 0U) | (1U << 3U));
                               }
                           });
    sim.bus.poke32(base, 0x14U, 1U << 1U);

    hephaestus::drivers::stm32_spi_h7 spi(desc, env);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi1;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);

    std::uint64_t ops = 0U;
    std::uint64_t errors = 0U;
    std::uint64_t max_ns = 0U;
    std::uint64_t hist[4] = {};
    const auto started = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - started < budget)
    {
        const std::uint8_t tx = static_cast<std::uint8_t>(ops);
        std::uint8_t rx = 0U;
        const auto t0 = std::chrono::steady_clock::now();
        const std::int32_t rc = spi.transfer(cfg.id, &tx, &rx, 1U, 8U);
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
        if (rc != hephaestus::hal::error::k_ok || rx != tx)
        {
            ++errors;
        }
        if (static_cast<std::uint64_t>(ns) > max_ns)
        {
            max_ns = static_cast<std::uint64_t>(ns);
        }
        const auto bucket = (ns < 1000) ? 0 : (ns < 10000) ? 1 : (ns < 100000) ? 2 : 3;
        hist[bucket] += 1U;
        ++ops;
        if (requested == 0 && ops >= 200U)
        {
            break;
        }
    }
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - started)
                                .count();
    std::cout << "workload_profile seconds=" << requested << " elapsed_ms=" << elapsed_ms
              << " ops=" << ops << " errors=" << errors << " max_ns=" << max_ns
              << " hist_lt1us=" << hist[0] << " hist_lt10us=" << hist[1]
              << " hist_lt100us=" << hist[2] << " hist_other=" << hist[3] << "\n";
    EXPECT_EQ(errors, 0U);
    EXPECT_GT(ops, 0U);
    EXPECT_GT(max_ns, 0U);
    EXPECT_EQ(hist[0] + hist[1] + hist[2] + hist[3], ops);
}

TEST(SpiDriverTest, Stm32h7Spi6DmaUsesBdmaWhenSupplied)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_spi_desc;
    const std::uintptr_t base = desc.instances[5].base;
    sim.bus.add_window(base, 0x40U, "SPI6");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_base, 0x100U, "BDMA");
    sim.bus.add_window(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0x40U, "DMAMUX2");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x00U && (val & (1U << 9U)) != 0U)
                               {
                                   sim.bus.poke32(base, 0x14U, 1U << 3U);
                               }
                           });
    sim.bus.set_write_hook(
        hephaestus::drivers::stm32h7_bdma::k_base,
        [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
        {
            reg_word = val;
            if ((off == 0x08U || off == 0x1CU) && (val & 1U) != 0U)
            {
                const std::uint32_t bit = (off == 0x08U) ? (1U << 1U) : (1U << 5U);
                const std::uint32_t isr =
                    sim.bus.peek32(hephaestus::drivers::stm32h7_bdma::k_base, 0U);
                sim.bus.poke32(hephaestus::drivers::stm32h7_bdma::k_base, 0U, isr | bit);
            }
        });

    hephaestus::drivers::stm32h7_bdma bdma(env);
    hephaestus::drivers::stm32_spi_h7 spi(desc, env, nullptr, nullptr,
                                          hephaestus::core::k_kernel_owner, &bdma);
    hephaestus::hal::spi_config cfg{};
    cfg.id = hephaestus::hal::spi_id::spi6;
    cfg.master = true;
    cfg.software_nss = true;
    ASSERT_EQ(spi.init(cfg), hephaestus::hal::error::k_ok);
    auto* tx = reinterpret_cast<std::uint8_t*>(0x38000000U);
    auto* rx = reinterpret_cast<std::uint8_t*>(0x38000020U);
    ASSERT_EQ(spi.transfer_dma(cfg.id, tx, rx, 4U, 8U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 0U) & 0x7FU,
              hephaestus::drivers::k_bdma_req_spi6_rx);
    EXPECT_EQ(sim.bus.peek32(hephaestus::drivers::stm32h7_bdma::k_dmamux2_base, 4U) & 0x7FU,
              hephaestus::drivers::k_bdma_req_spi6_tx);
}

} // namespace
