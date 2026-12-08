// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/sd_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace
{

class mock_sdio_hooks final : public hephaestus::drivers::stm32_sdio_board_hooks
{
public:
    void prepare_pins_and_clocks(hephaestus::core::mmio_bus&) noexcept override
    {
        ++calls;
    }
    std::uint32_t calls{0U};
};

class mock_sdmmc_hooks final : public hephaestus::drivers::stm32_sdmmc_board_hooks
{
public:
    void prepare_pins_and_clocks(hephaestus::core::mmio_bus&) noexcept override
    {
        ++calls;
    }
    std::uint32_t calls{0U};
};

class mock_zynq_sdhci_hooks final : public hephaestus::drivers::zynq_sdhci_board_hooks
{
public:
    void prepare_clocks_and_mio(hephaestus::core::mmio_bus&) noexcept override
    {
        ++prep_calls;
    }
    bool is_card_inserted_mio(hephaestus::core::mmio_bus&) noexcept override
    {
        return card_in;
    }
    std::uint32_t prep_calls{0U};
    bool card_in{true};
};

} // namespace

TEST(SdDriverTest, Stm32SdioCommandPollReadWriteAndErrorRecovery)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_sdio_desc;
    sim.bus.add_window(desc.sdio_base, 0x100U, "SDIO");

    mock_sdio_hooks hooks;
    hephaestus::drivers::stm32_sdio sdio(desc, env, nullptr, &hooks);

    ASSERT_EQ(sdio.bringup(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(hooks.calls, 1U);
    // ES0182 erratum: no BYPASS (bit 10), NEGEDGE (bit 13), or HWFC_EN (bit 14).
    const std::uint32_t clkcr = sim.bus.peek32(desc.sdio_base, 0x04U);
    EXPECT_EQ(clkcr & ((1U << 10U) | (1U << 13U) | (1U << 14U)), 0U);
    EXPECT_EQ(clkcr & 0xFFU, 118U);

    // Command simulation: CMD0 sets CMDSENT; ACMD41 sets CCRCFAIL (tolerated for r3).
    sim.bus.set_write_hook(desc.sdio_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x0CU)
                               {
                                   const std::uint32_t idx = val & 0x3FU;
                                   if (idx == 0U)
                                   {
                                       sim.bus.poke32(desc.sdio_base, 0x34U, 1U << 7U); // CMDSENT
                                   }
                                   else if (idx == 41U)
                                   {
                                       sim.bus.poke32(desc.sdio_base, 0x34U, 1U << 0U); // CCRCFAIL
                                       sim.bus.poke32(desc.sdio_base, 0x14U, 0x80FF8000U);
                                   }
                                   else
                                   {
                                       sim.bus.poke32(desc.sdio_base, 0x34U, 1U << 6U); // CMDREND
                                   }
                               }
                               else if (off == 0x38U) // ICR
                               {
                                   const std::uint32_t sta = sim.bus.peek32(desc.sdio_base, 0x34U);
                                   sim.bus.poke32(desc.sdio_base, 0x34U, sta & ~val);
                               }
                           });

    EXPECT_EQ(sdio.send_command(0U, 0U, hephaestus::hal::sd_response_type::none),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdio.send_command(41U, 0x40300000U, hephaestus::hal::sd_response_type::r3),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdio.response(0U), 0x80FF8000U);

    // Polled block read + invalid/overflow guards.
    std::array<std::uint8_t, 512U> rbuf{};
    EXPECT_EQ(sdio.complete_read_transfer(nullptr, 1U), hephaestus::hal::sdio_error::bus_error);

    std::uint32_t fifo_reads = 0U;
    sim.bus.set_read_hook(desc.sdio_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x34U)
                              {
                                  return (1U << 15U) | (1U << 8U); // RXFIFOHF | DATAEND
                              }
                              if (off == 0x80U)
                              {
                                  const std::uint32_t word = 0x04030201U + fifo_reads;
                                  ++fifo_reads;
                                  return word;
                              }
                              return stored;
                          });
    ASSERT_EQ(sdio.begin_read_transfer(512U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdio.complete_read_transfer(rbuf.data(), 1U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(fifo_reads, 128U);
    EXPECT_EQ(rbuf[0U], 0x01U);
    EXPECT_EQ(rbuf[3U], 0x04U);
    sdio.finish_transfer();
}

TEST(SdDriverTest, Stm32H7SdmmcIdmaCoherencyAndErrorLatch)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    mock_sdmmc_hooks hooks;
    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env, &hooks);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(hooks.calls, 1U);

    sim.bus.set_write_hook(desc.sdmmc_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x0CU && (val & (1U << 12U)) != 0U)
                               {
                                   sim.bus.poke32(desc.sdmmc_base, 0x34U,
                                                  (1U << 6U) | (1U << 8U)); // CMDREND | DATAEND
                               }
                               else if (off == 0x38U)
                               {
                                   const std::uint32_t sta = sim.bus.peek32(desc.sdmmc_base, 0x34U);
                                   sim.bus.poke32(desc.sdmmc_base, 0x34U, sta & ~val);
                               }
                           });

    std::array<std::uint8_t, 512U> block{};
    block[0U] = 0x5AU;
    sim.cache.clear();
    ASSERT_EQ(sdmmc.idma_write_block(16U, block.data()), hephaestus::hal::sdio_error::ok);
    const auto wops = sim.cache.ops();
    ASSERT_GE(wops.size(), 2U);
    EXPECT_EQ(wops[0U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean);
    EXPECT_EQ(wops[0U].size, 512U);

    sim.cache.clear();
    ASSERT_EQ(sdmmc.idma_read_block(16U, block.data()), hephaestus::hal::sdio_error::ok);
    const auto rops = sim.cache.ops();
    ASSERT_FALSE(rops.empty());
    bool saw_invalidate_512 = false;
    for (const auto& op : rops)
    {
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
            op.size == 512U)
        {
            saw_invalidate_512 = true;
        }
    }
    EXPECT_TRUE(saw_invalidate_512);

    // Inject IDMATE -> bus_error.
    sim.bus.set_write_hook(desc.sdmmc_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x0CU && (val & (1U << 12U)) != 0U)
                               {
                                   sim.bus.poke32(desc.sdmmc_base, 0x34U,
                                                  (1U << 6U) | (1U << 27U)); // CMDREND | IDMATE
                               }
                               else if (off == 0x38U)
                               {
                                   const std::uint32_t sta = sim.bus.peek32(desc.sdmmc_base, 0x34U);
                                   sim.bus.poke32(desc.sdmmc_base, 0x34U, sta & ~val);
                               }
                           });
    EXPECT_EQ(sdmmc.idma_read_block(16U, block.data()), hephaestus::hal::sdio_error::bus_error);
}

TEST(SdDriverTest, ZynqSdhciHonestDmaRejectionIrqLatchAndTransfer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_sdhci_desc;
    sim.bus.add_window(desc.sdio_base, 0x100U, "SD0");

    mock_zynq_sdhci_hooks hooks;
    sim.bus.poke32(desc.sdio_base, 0x40U, 50U << 8U);                 // Base clock 50 MHz
    sim.bus.poke32(desc.sdio_base, 0x24U, (1U << 16U) | (1U << 20U)); // CARD_INS | DAT0=1
    hephaestus::sim::register_rule status_w1c{};
    status_w1c.w1c_mask = 0xFFFFFFFFU;
    sim.bus.set_register_rule(desc.sdio_base, 0x30U, status_w1c);
    bool fail_next_data = false;
    std::uint32_t last_cmd_index = 0U;
    sim.bus.set_write_hook(
        desc.sdio_base,
        [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
        {
            if (off == 0x2CU) // CLK_TO_RST: auto clear resets and keep INT_STABLE
            {
                reg_word = (val & ~((1U << 24U) | (1U << 25U) | (1U << 26U))) | (1U << 1U);
            }
            else if (off == 0x0CU) // CMD trigger -> CMD_COMPLETE | XFER_COMPLETE | BUF_RD_RDY
            {
                reg_word = val;
                const std::uint32_t idx = (val >> 24U) & 0x3FU;
                last_cmd_index = idx;
                if (idx == 9U)
                {
                    sim.bus.poke32(desc.sdio_base, 0x10U, 0xAABBCC00U);
                    sim.bus.poke32(desc.sdio_base, 0x1CU, 0x00112233U);
                }
                const std::uint32_t data_err = (fail_next_data && idx == 18U) ? (1U << 15U) : 0U;
                sim.bus.poke32(desc.sdio_base, 0x30U,
                               (1U << 0U) | (1U << 1U) | (1U << 5U) | data_err);
            }
            else if (off != 0x30U)
            {
                reg_word = val;
            }
        });

    hephaestus::drivers::zynq_sdhci sdhci(desc, env, &hooks);
    ASSERT_EQ(sdhci.bringup(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(hooks.prep_calls, 1U);
    EXPECT_TRUE(sdhci.card_inserted());

    EXPECT_EQ(sdhci.set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdhci.transfer_mode(), hephaestus::hal::sdio_transfer_mode::dma);

    alignas(4) std::uint8_t block[512]{};
    EXPECT_EQ(sdhci.read_block_sdma(0x200U, block + 1), hephaestus::hal::sdio_error::unsupported);
    sim.cache.clear();
    ASSERT_EQ(sdhci.read_block_sdma(0x200U, block), hephaestus::hal::sdio_error::ok);
    std::uint32_t cleans = 0U;
    std::uint32_t invalidates = 0U;
    const auto block_addr = reinterpret_cast<std::uintptr_t>(block);
    for (const auto& op : sim.cache.ops())
    {
        if (op.addr != block_addr || op.size != 512U)
        {
            continue;
        }
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean)
        {
            EXPECT_EQ(invalidates, 0U);
            ++cleans;
        }
        if (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate)
        {
            ++invalidates;
        }
    }
    EXPECT_EQ(cleans, 1U);
    EXPECT_EQ(invalidates, 2U);

    sim.cache.clear();
    sim.cache.set_maintenance_line_bytes(32U);
    alignas(32) std::uint8_t line_owner[512U + 32U]{};
    EXPECT_EQ(sdhci.read_block_sdma(0x200U, line_owner + 4U),
              hephaestus::hal::sdio_error::unsupported);
    EXPECT_TRUE(sim.cache.ops().empty());
    sim.cache.set_maintenance_line_bytes(1U);
    EXPECT_EQ(sim.bus.peek32(desc.sdio_base, 0x00U),
              static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(block)));
    const std::uint32_t blk = sim.bus.peek32(desc.sdio_base, 0x04U);
    EXPECT_EQ(blk & 0x7000U, 7U << 12U);
    const std::uint32_t cmd = sim.bus.peek32(desc.sdio_base, 0x0CU);
    EXPECT_EQ((cmd >> 24U) & 0x3FU, 17U);
    EXPECT_NE(cmd & 1U, 0U);

    alignas(4) std::uint8_t blocks[1024]{};
    ASSERT_EQ(sdhci.read_blocks_sdma(0x200U, blocks, 2U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(last_cmd_index, 18U);
    EXPECT_EQ(sim.bus.peek32(desc.sdio_base, 0x04U) >> 16U, 2U);
    EXPECT_NE(sim.bus.peek32(desc.sdio_base, 0x0CU) & (1U << 5U), 0U);

    fail_next_data = true;
    EXPECT_NE(sdhci.read_blocks_sdma(0x200U, blocks, 2U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(last_cmd_index, 12U);

    // GIC IRQ latch check
    sim.bus.poke32(desc.sdio_base, 0x30U, 1U << 0U);
    EXPECT_TRUE(sdhci.handle_irq_by_gic_id(desc.gic_irq));
    EXPECT_EQ(sim.bus.peek32(desc.sdio_base, 0x30U), 0U);

    // Long response R2 CSD shift reconstruction check
    ASSERT_EQ(sdhci.send_command(9U, 0x12340000U, hephaestus::hal::sd_response_type::long_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdhci.response(3U), 0xAABBCC00U << 8U);
}

TEST(SdDriverTest, Stm32SdSpiUsesSocSpecificPrescalersAndCs)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& spi_desc = hephaestus::drivers::k_stm32f207_spi_desc;
    const auto& gpio_desc = hephaestus::drivers::k_stm32f207_gpio_desc;
    const std::uintptr_t spi1_base = spi_desc.instances[0U].base;
    sim.bus.add_window(spi1_base, 0x40U, "SPI1");
    sim.bus.add_window(gpio_desc.base, 0x40U, "GPIOA");

    hephaestus::drivers::stm32_spi spi(spi_desc, env);
    hephaestus::drivers::stm32_gpio_driver gpio(gpio_desc, env);
    hephaestus::drivers::stm32_sd_spi sd_spi(hephaestus::drivers::k_stm32f207_sd_spi_desc, env, spi,
                                             gpio);

    ASSERT_EQ(sd_spi.bringup(), hephaestus::hal::sdio_error::ok);
    EXPECT_TRUE(sim.clocks.is_enabled(
        hephaestus::drivers::clock_token_gpio(hephaestus::hal::gpio_port::A)));
    EXPECT_TRUE(
        sim.clocks.is_enabled(hephaestus::drivers::clock_token_spi(hephaestus::hal::spi_id::spi1)));
    // CS (PA4) deselected high via BSRR bit 4
    EXPECT_EQ(sim.bus.peek32(gpio_desc.base, 0x18U), 1U << 4U);

    ASSERT_EQ(sd_spi.set_init_clock(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ((sim.bus.peek32(spi1_base, 0x00U) >> 3U) & 0x7U, 7U); // BR=div256

    ASSERT_EQ(sd_spi.set_data_clock(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ((sim.bus.peek32(spi1_base, 0x00U) >> 3U) & 0x7U, 2U); // BR=div8

    sd_spi.select();
    EXPECT_EQ(sim.bus.peek32(gpio_desc.base, 0x18U), 1U << (4U + 16U));
    sd_spi.deselect();
    EXPECT_EQ(sim.bus.peek32(gpio_desc.base, 0x18U), 1U << 4U);
}

TEST(SdDriverTest, ZynqSdmaTimeoutClearsStaleCompletionAndHonorsBoundary)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_zynq7000_sdhci_desc;
    desc.poll_timeout = 4U;
    sim.bus.add_window(desc.sdio_base, 0x100U, "SD0");
    sim.bus.poke32(desc.sdio_base, 0x40U, 50U << 8U);
    sim.bus.poke32(desc.sdio_base, 0x24U, (1U << 16U) | (1U << 20U));
    hephaestus::sim::register_rule status_w1c{};
    status_w1c.w1c_mask = 0xFFFFFFFFU;
    sim.bus.set_register_rule(desc.sdio_base, 0x30U, status_w1c);
    bool saw_dat_reset = false;
    std::uint32_t last_cmd = 0U;
    bool boundary = false;
    sim.bus.set_write_hook(
        desc.sdio_base,
        [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
        {
            if (off == 0x2CU)
            {
                if ((val & (1U << 26U)) != 0U)
                {
                    saw_dat_reset = true;
                }
                reg_word = (val & ~((1U << 24U) | (1U << 25U) | (1U << 26U))) | (1U << 1U);
            }
            else if (off == 0x0CU)
            {
                reg_word = val;
                last_cmd = (val >> 24U) & 0x3FU;
                if (boundary && last_cmd == 17U)
                {
                    sim.bus.poke32(desc.sdio_base, 0x00U, 0x80000U);
                    sim.bus.poke32(desc.sdio_base, 0x30U, (1U << 0U) | (1U << 3U));
                }
            }
            else if (off != 0x30U)
            {
                reg_word = val;
            }
        });

    mock_zynq_sdhci_hooks hooks;
    hephaestus::drivers::zynq_sdhci sdhci(desc, env, &hooks);
    ASSERT_EQ(sdhci.bringup(), hephaestus::hal::sdio_error::ok);
    EXPECT_NE(sim.bus.peek32(desc.sdio_base, 0x34U) & (1U << 3U), 0U);

    alignas(32) std::array<std::uint8_t, 512U> block{};
    saw_dat_reset = false;
    EXPECT_EQ(sdhci.read_block_sdma(0x200U, block.data()), hephaestus::hal::sdio_error::timeout);
    EXPECT_TRUE(saw_dat_reset);
    sim.bus.poke32(desc.sdio_base, 0x30U, 1U << 1U);
    EXPECT_EQ(sdhci.read_block_sdma(0x200U, block.data()), hephaestus::hal::sdio_error::timeout);

    alignas(32) std::array<std::uint8_t, 1024U> blocks{};
    last_cmd = 0U;
    EXPECT_EQ(sdhci.read_blocks_sdma(0x200U, blocks.data(), 2U),
              hephaestus::hal::sdio_error::device_owned);
    EXPECT_EQ(last_cmd, 12U);

    boundary = true;
    auto* crossed = reinterpret_cast<std::uint8_t*>(static_cast<std::uintptr_t>(0x7FE00U));
    EXPECT_EQ(sdhci.read_block_sdma(0x200U, crossed), hephaestus::hal::sdio_error::device_owned);
    bool rewrote = false;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == desc.sdio_base && rec.offset == 0x00U &&
            rec.value == 0x80000U)
        {
            rewrote = true;
        }
    }
    EXPECT_FALSE(rewrote);
}

TEST(SdDriverTest, H7IdmaTimeoutDoesNotReuseTheBounceWhileDpsmIsActive)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    desc.cmd_timeout_polls = 2U;
    desc.data_timeout_polls = 2U;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");
    std::uint32_t idma_off = 0U;
    sim.bus.set_write_hook(desc.sdmmc_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x50U && val == 0U)
                               {
                                   ++idma_off;
                               }
                           });
    sim.bus.set_read_hook(desc.sdmmc_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x34U && idma_off >= 2U)
                              {
                                  return stored | (1U << 12U);
                              }
                              return stored;
                          });

    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    alignas(32) std::array<std::uint8_t, 512U> block{};
    EXPECT_EQ(sdmmc.idma_read_block(16U, block.data()), hephaestus::hal::sdio_error::timeout);
    sim.cache.clear();
    EXPECT_EQ(sdmmc.idma_read_block(16U, block.data()), hephaestus::hal::sdio_error::device_owned);
    EXPECT_TRUE(sim.cache.ops().empty());
    sdmmc.abort_transfer();
    EXPECT_TRUE(sdmmc.dma_failed_need_retry());
}

TEST(SdDriverTest, SdioAbortKeepsTheLeaseWhenDmaEnStaysSet)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_sdio_desc;
    sim.bus.add_window(desc.sdio_base, 0x100U, "SDIO");
    constexpr std::uintptr_t k_dma2 = 0x40026400U;
    constexpr std::uint32_t k_stream6_cr = 0xA0U;
    sim.bus.add_window(k_dma2, 0x400U, "DMA2");
    sim.bus.set_read_hook(k_dma2,
                          [](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == k_stream6_cr)
                              {
                                  return stored | 1U;
                              }
                              return stored;
                          });

    hephaestus::drivers::stm32_dma_v2 dma(hephaestus::drivers::k_stm32f407_dma_desc, env);
    hephaestus::drivers::stm32_sdio sdio(desc, env, &dma, nullptr);
    sdio.abort_transfer();
    EXPECT_TRUE(sdio.dma_failed_need_retry());

    hephaestus::drivers::stm32_sdio idle(desc, env, nullptr, nullptr);
    idle.abort_transfer();
    EXPECT_FALSE(idle.dma_failed_need_retry());
}
