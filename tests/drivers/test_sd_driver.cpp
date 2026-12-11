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

namespace
{

struct h7_cmd_record
{
    std::uint8_t cmd{0U};
    std::uint32_t arg{0U};
    bool cmd_trans{false};
    bool cmd_stop{false};
    std::uint32_t dlen{0U};
    std::uint32_t dctrl{0U};
    std::uint32_t idmactrl{0U};
    std::uint32_t idmabase0{0U};
};

class h7_sdmmc_sim_card
{
public:
    explicit h7_sdmmc_sim_card(hephaestus::sim::sim_mmio_bus& bus, std::uintptr_t base) noexcept
        : m_bus(bus)
        , m_base(base)
    {
        install();
    }

    void reset_log() noexcept
    {
        m_cmd_count = 0U;
    }

    [[nodiscard]] std::uint32_t cmd_count() const noexcept
    {
        return m_cmd_count;
    }

    [[nodiscard]] const h7_cmd_record& cmd_at(std::uint32_t idx) const noexcept
    {
        return m_cmds[idx];
    }

    [[nodiscard]] std::uint32_t fifo_bytes_written() const noexcept
    {
        return m_fifo_wr_words * 4U;
    }

    [[nodiscard]] std::uint32_t fifo_written_word(std::uint32_t idx) const noexcept
    {
        return m_fifo_wr_data[idx];
    }

    void set_rx_pattern(std::uint8_t seed, std::uint32_t bytes) noexcept
    {
        m_rx_bytes = bytes;
        for (std::uint32_t i = 0U; i < bytes / 4U; ++i)
        {
            const std::uint32_t b0 = static_cast<std::uint8_t>(seed + (i * 4U) + 0U);
            const std::uint32_t b1 = static_cast<std::uint8_t>(seed + (i * 4U) + 1U);
            const std::uint32_t b2 = static_cast<std::uint8_t>(seed + (i * 4U) + 2U);
            const std::uint32_t b3 = static_cast<std::uint8_t>(seed + (i * 4U) + 3U);
            m_fifo_rd_data[i] = b0 | (b1 << 8U) | (b2 << 16U) | (b3 << 24U);
        }
    }

    std::uint16_t card_rca{0x1234U};
    std::uint32_t next_cmd_timeout_mask{0U};
    std::uint32_t next_r1_error{0U};
    std::uint8_t r1_error_on_cmd{0U};
    bool inject_next_idmate{false};
    bool inject_next_dcrcfail{false};
    bool hold_dpsmact{false};
    std::uint32_t cmd13_busy_polls{0U};
    bool card_saw_illegal_cmd{false};

private:
    static constexpr std::uint32_t k_sta_dcrcfail = 1U << 1U;
    static constexpr std::uint32_t k_sta_ctimeout = 1U << 2U;
    static constexpr std::uint32_t k_sta_cmdrend = 1U << 6U;
    static constexpr std::uint32_t k_sta_cmdsent = 1U << 7U;
    static constexpr std::uint32_t k_sta_dataend = 1U << 8U;
    static constexpr std::uint32_t k_sta_dpsmact = 1U << 12U;
    static constexpr std::uint32_t k_sta_txfifohe = 1U << 14U;
    static constexpr std::uint32_t k_sta_rxfifohf = 1U << 15U;
    static constexpr std::uint32_t k_sta_idmate = 1U << 27U;

    void install() noexcept
    {
        m_bus.set_write_hook(m_base,
                             [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                             { on_write(off, val, reg_word); });
        m_bus.set_read_hook(m_base,
                            [this](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                            { return on_read(off, stored); });
    }

    void on_write(std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word) noexcept
    {
        if (off == 0x50U) // IDMACTRLR
        {
            if ((m_bus.peek32(m_base, 0x34U) & k_sta_dpsmact) == 0U)
            {
                reg_word = val;
            }
            return;
        }
        reg_word = val;

        if (off == 0x38U) // ICR
        {
            const std::uint32_t sta = m_bus.peek32(m_base, 0x34U);
            m_bus.poke32(m_base, 0x34U, sta & ~val);
            return;
        }

        if (off == 0x80U) // FIFO write (polled TX)
        {
            if (m_fifo_wr_words < m_fifo_wr_data.size())
            {
                m_fifo_wr_data[m_fifo_wr_words] = val;
            }
            ++m_fifo_wr_words;
            const std::uint32_t dlen = m_bus.peek32(m_base, 0x28U);
            if ((m_fifo_wr_words * 4U) >= dlen && dlen != 0U)
            {
                std::uint32_t sta = m_bus.peek32(m_base, 0x34U);
                sta &= ~(k_sta_txfifohe | k_sta_dpsmact);
                sta |= inject_next_dcrcfail ? k_sta_dcrcfail : k_sta_dataend;
                inject_next_dcrcfail = false;
                m_bus.poke32(m_base, 0x34U, sta);
            }
            return;
        }

        if (off == 0x0CU && (val & (1U << 12U)) != 0U) // CMDR with CPSMEN
        {
            const auto cmd = static_cast<std::uint8_t>(val & 0x3FU);
            const std::uint32_t arg = m_bus.peek32(m_base, 0x08U);
            const bool cmd_trans = (val & (1U << 6U)) != 0U;
            const bool cmd_stop = (val & (1U << 7U)) != 0U;
            const std::uint32_t dlen = m_bus.peek32(m_base, 0x28U);
            const std::uint32_t dctrl = m_bus.peek32(m_base, 0x2CU);
            const std::uint32_t idmactrl = m_bus.peek32(m_base, 0x50U);
            const std::uint32_t idmabase0 = m_bus.peek32(m_base, 0x58U);

            if (m_cmd_count < m_cmds.size())
            {
                m_cmds[m_cmd_count] =
                    h7_cmd_record{cmd, arg, cmd_trans, cmd_stop, dlen, dctrl, idmactrl, idmabase0};
                ++m_cmd_count;
            }

            std::uint32_t sta = m_bus.peek32(m_base, 0x34U);
            const std::uint32_t waitresp = (val >> 8U) & 3U;

            if (cmd == 12U && !m_card_in_transfer)
            {
                // Mimic real SD card: CMD12 while in tran latches ILLEGAL_COMMAND & times out.
                card_saw_illegal_cmd = true;
                m_bus.poke32(m_base, 0x34U,
                             (cmd_stop ? (sta & ~k_sta_dpsmact) : sta) | k_sta_ctimeout);
                return;
            }

            if ((next_cmd_timeout_mask & (1U << (cmd & 31U))) != 0U)
            {
                next_cmd_timeout_mask &= ~(1U << (cmd & 31U));
                if (cmd_trans && (dctrl & (1U << 1U)) != 0U)
                {
                    sta |= k_sta_dpsmact; // DTDIR=1 arms DPSM before response timeout.
                }
                m_bus.poke32(m_base, 0x34U, sta | k_sta_ctimeout);
                return;
            }

            if (cmd_stop)
            {
                m_card_in_transfer = false;
                sta &= ~(k_sta_dpsmact | k_sta_txfifohe | k_sta_rxfifohf);
            }

            if (waitresp == 0U)
            {
                m_bus.poke32(m_base, 0x34U, sta | k_sta_cmdsent);
                return;
            }

            std::uint32_t resp1 = 0x00000900U; // tran + ready_for_data
            if (cmd == 3U)
            {
                resp1 = (static_cast<std::uint32_t>(card_rca) << 16U) | 0x0500U;
            }
            else if (cmd == 13U && cmd13_busy_polls > 0U)
            {
                --cmd13_busy_polls;
                resp1 = (7U << 9U); // prg state, not ready_for_data
            }

            if (card_saw_illegal_cmd)
            {
                resp1 |= (1U << 22U);
                card_saw_illegal_cmd = false;
            }

            if (next_r1_error != 0U && (r1_error_on_cmd == 0U || r1_error_on_cmd == cmd))
            {
                resp1 |= next_r1_error;
                next_r1_error = 0U;
                r1_error_on_cmd = 0U;
            }

            m_bus.poke32(m_base, 0x14U, resp1);
            sta |= k_sta_cmdrend;

            const bool is_r1_err = (resp1 & 0xFDF98008U) != 0U;
            if (cmd_trans)
            {
                if (is_r1_err)
                {
                    // Host CPSM starts DPSM anyway on CMDREND, while card stays in tran.
                    m_card_in_transfer = false;
                    sta |= k_sta_dpsmact;
                }
                else if (inject_next_idmate && (idmactrl & 1U) != 0U)
                {
                    inject_next_idmate = false;
                    m_card_in_transfer = (cmd == 18U || cmd == 25U);
                    sta |= k_sta_idmate | k_sta_dpsmact;
                }
                else if (inject_next_dcrcfail)
                {
                    inject_next_dcrcfail = false;
                    m_card_in_transfer = (cmd == 18U || cmd == 25U);
                    sta |= k_sta_dcrcfail;
                }
                else if ((idmactrl & 1U) != 0U)
                {
                    m_card_in_transfer = (cmd == 18U || cmd == 25U);
                    sta |= k_sta_dataend;
                    if (hold_dpsmact)
                    {
                        sta |= k_sta_dpsmact;
                    }
                }
                else
                {
                    // Polled FIFO transfer setup.
                    m_card_in_transfer = (cmd == 18U || cmd == 25U);
                    sta |= k_sta_dpsmact;
                    if ((dctrl & (1U << 1U)) == 0U)
                    {
                        m_fifo_wr_words = 0U;
                        sta |= k_sta_txfifohe;
                    }
                    else
                    {
                        m_fifo_rd_words = 0U;
                        sta |= k_sta_rxfifohf;
                    }
                }
            }

            m_bus.poke32(m_base, 0x34U, sta);
        }
    }

    std::uint32_t on_read(std::uint32_t off, std::uint32_t stored) noexcept
    {
        if (off == 0x80U) // FIFO read (polled RX)
        {
            const std::uint32_t word =
                (m_fifo_rd_words < m_fifo_rd_data.size()) ? m_fifo_rd_data[m_fifo_rd_words] : 0U;
            ++m_fifo_rd_words;
            if ((m_fifo_rd_words * 4U) >= m_rx_bytes && m_rx_bytes != 0U)
            {
                std::uint32_t sta = m_bus.peek32(m_base, 0x34U);
                sta &= ~(k_sta_rxfifohf | k_sta_dpsmact);
                sta |= k_sta_dataend;
                m_bus.poke32(m_base, 0x34U, sta);
            }
            return word;
        }
        if (off == 0x34U && hold_dpsmact)
        {
            return stored | k_sta_dpsmact;
        }
        return stored;
    }

    hephaestus::sim::sim_mmio_bus& m_bus;
    std::uintptr_t m_base;
    std::array<h7_cmd_record, 64U> m_cmds{};
    std::uint32_t m_cmd_count{0U};
    std::array<std::uint32_t, 512U> m_fifo_wr_data{};
    std::uint32_t m_fifo_wr_words{0U};
    std::array<std::uint32_t, 512U> m_fifo_rd_data{};
    std::uint32_t m_fifo_rd_words{0U};
    std::uint32_t m_rx_bytes{0U};
    bool m_card_in_transfer{false};
};

} // namespace

TEST(SdDriverTest, H7PolledMultiBlockCmd25AndCmd18Transfer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    desc.cmd_timeout_polls = 64U;
    desc.data_timeout_polls = 64U;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    h7_sdmmc_sim_card card(sim.bus, desc.sdmmc_base);
    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.set_bus_width_4bit(true), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.set_data_clock(), hephaestus::hal::sdio_error::ok);
    EXPECT_NE(sim.bus.peek32(desc.sdmmc_base, 0x04U) & (1U << 14U), 0U);

    constexpr std::uint32_t k_blocks = 4U;
    constexpr std::uint32_t k_bytes = k_blocks * 512U;
    std::array<std::uint8_t, k_bytes> tx{};
    for (std::uint32_t i = 0U; i < k_bytes; ++i)
    {
        tx[i] = static_cast<std::uint8_t>((i * 13U) ^ 0x5AU);
    }

    card.reset_log();
    ASSERT_EQ(sdmmc.begin_write_transfer(k_bytes), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(25U, 100U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.complete_write_transfer(tx.data(), k_blocks), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(card.fifo_bytes_written(), k_bytes);
    for (std::uint32_t w = 0U; w < k_bytes / 4U; ++w)
    {
        const std::uint32_t exp = static_cast<std::uint32_t>(tx[(w * 4U) + 0U]) |
                                  (static_cast<std::uint32_t>(tx[(w * 4U) + 1U]) << 8U) |
                                  (static_cast<std::uint32_t>(tx[(w * 4U) + 2U]) << 16U) |
                                  (static_cast<std::uint32_t>(tx[(w * 4U) + 3U]) << 24U);
        EXPECT_EQ(card.fifo_written_word(w), exp);
    }
    ASSERT_EQ(sdmmc.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    sdmmc.finish_transfer();
    EXPECT_FALSE(card.card_saw_illegal_cmd);

    // Polled multi-block read across 4 blocks (2048 bytes).
    card.set_rx_pattern(0x31U, k_bytes);
    std::array<std::uint8_t, k_bytes> rx{};
    ASSERT_EQ(sdmmc.begin_read_transfer(k_bytes), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(18U, 100U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.complete_read_transfer(rx.data(), k_blocks), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    sdmmc.finish_transfer();
    for (std::uint32_t i = 0U; i < k_bytes; ++i)
    {
        EXPECT_EQ(rx[i], static_cast<std::uint8_t>(0x31U + i));
    }

    // DCRCFAIL on multi-block polled write must return crc_fail cleanly and allow retry.
    card.inject_next_dcrcfail = true;
    ASSERT_EQ(sdmmc.begin_write_transfer(k_bytes), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(25U, 100U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.complete_write_transfer(tx.data(), k_blocks),
              hephaestus::hal::sdio_error::crc_fail);
}

TEST(SdDriverTest, H7MultiBlockIdmaReadAndWriteCacheAndProtocol)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    desc.cmd_timeout_polls = 64U;
    desc.data_timeout_polls = 64U;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    h7_sdmmc_sim_card card(sim.bus, desc.sdmmc_base);
    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);

    // Verify CMD3 auto-latches RCA into the driver for subsequent CMD13 busy polling.
    ASSERT_EQ(sdmmc.send_command(3U, 0U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.rca(), 0x1234U);

    alignas(32) std::array<std::uint8_t, 2048U> buf{};
    const auto expected_base32 =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(buf.data()));

    // Multi-block write (4 blocks): CMD25 (CMDTRANS) -> DATAEND -> CMD12 -> CMD13(rca<<16).
    card.reset_log();
    card.cmd13_busy_polls = 2U;
    sim.cache.clear();
    ASSERT_EQ(sdmmc.idma_write_blocks(4096U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.idma_transfer_count(), 1U);
    EXPECT_EQ(sdmmc.dma_fallback_count(), 0U);
    ASSERT_GE(card.cmd_count(), 5U);
    EXPECT_EQ(card.cmd_at(0U).cmd, 25U);
    EXPECT_EQ(card.cmd_at(0U).arg, 4096U);
    EXPECT_TRUE(card.cmd_at(0U).cmd_trans);
    EXPECT_EQ(card.cmd_at(0U).dlen, 2048U);
    EXPECT_EQ(card.cmd_at(0U).dctrl & (1U << 1U), 0U); // DTDIR=0 (write)
    EXPECT_EQ(card.cmd_at(0U).idmactrl, 1U);
    EXPECT_EQ(card.cmd_at(0U).idmabase0, expected_base32);
    EXPECT_EQ(card.cmd_at(1U).cmd, 12U);
    EXPECT_FALSE(card.cmd_at(1U).cmd_stop);
    EXPECT_EQ(card.cmd_at(2U).cmd, 13U);
    EXPECT_EQ(card.cmd_at(2U).arg, 0x12340000U);

    const auto wops = sim.cache.ops();
    ASSERT_EQ(wops.size(), 2U);
    EXPECT_EQ(wops[0U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean);
    EXPECT_EQ(wops[0U].size, 2048U);
    EXPECT_EQ(wops[1U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::dsb);

    // Single-block IDMA write: CMD24 without CMD12.
    card.reset_log();
    ASSERT_EQ(sdmmc.idma_write_blocks(4100U, buf.data(), 1U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(card.cmd_count(), 2U);
    EXPECT_EQ(card.cmd_at(0U).cmd, 24U);
    EXPECT_EQ(card.cmd_at(0U).dlen, 512U);
    EXPECT_EQ(card.cmd_at(1U).cmd, 13U);

    // Multi-block IDMA read (4 blocks): CMD18 -> CMD12(CMDSTOP), clean+inv pre and inv post.
    card.reset_log();
    sim.cache.clear();
    ASSERT_EQ(sdmmc.idma_read_blocks(4096U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(card.cmd_count(), 2U);
    EXPECT_EQ(card.cmd_at(0U).cmd, 18U);
    EXPECT_EQ(card.cmd_at(0U).dlen, 2048U);
    EXPECT_NE(card.cmd_at(0U).dctrl & (1U << 1U), 0U); // DTDIR=1 (read)
    EXPECT_EQ(card.cmd_at(0U).idmactrl, 1U);
    EXPECT_EQ(card.cmd_at(0U).idmabase0, expected_base32);
    EXPECT_EQ(card.cmd_at(1U).cmd, 12U);
    EXPECT_TRUE(card.cmd_at(1U).cmd_stop);
    EXPECT_FALSE(card.card_saw_illegal_cmd);

    const auto rops = sim.cache.ops();
    ASSERT_EQ(rops.size(), 5U);
    EXPECT_EQ(rops[0U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::clean);
    EXPECT_EQ(rops[0U].size, 2048U);
    EXPECT_EQ(rops[1U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);
    EXPECT_EQ(rops[1U].size, 2048U);
    EXPECT_EQ(rops[2U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::dsb);
    EXPECT_EQ(rops[3U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate);
    EXPECT_EQ(rops[3U].size, 2048U);
    EXPECT_EQ(rops[4U].type, hephaestus::sim::sim_dma_cache_ops::cache_op::kind::dsb);

    // Single-block IDMA read: CMD17 without CMD12.
    card.reset_log();
    ASSERT_EQ(sdmmc.idma_read_blocks(4100U, buf.data(), 1U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(card.cmd_count(), 1U);
    EXPECT_EQ(card.cmd_at(0U).cmd, 17U);
    EXPECT_EQ(card.cmd_at(0U).dlen, 512U);
}

TEST(SdDriverTest, H7IdmaRejectsUnalignedAndInaccessibleBuffersZeroSideEffects)
{
    hephaestus::sim::sim_environment sim;
    sim.cache.set_maintenance_line_bytes(32U);
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);

    alignas(32) std::array<std::uint8_t, 4096U> buf{};
    sim.bus.clear_trace();
    sim.cache.clear();

    // Unaligned to 4B or 32B cache line must fail before cache or MMIO activity.
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, buf.data() + 1U, 4U),
              hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, buf.data() + 4U, 4U),
              hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, buf.data() + 1U, 4U),
              hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, buf.data() + 4U, 4U),
              hephaestus::hal::sdio_error::unsupported);

    // Non-D1 bus-matrix domains unreachable by SDMMC1 IDMA must be rejected.
    auto* dtcm = reinterpret_cast<std::uint8_t*>(0x20000000U);
    auto* d2_sram1 = reinterpret_cast<std::uint8_t*>(0x30000000U);
    auto* d3_sram4 = reinterpret_cast<std::uint8_t*>(0x38000000U);
    auto* flash = reinterpret_cast<std::uint8_t*>(0x08000000U);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, dtcm, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, d2_sram1, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, d3_sram4, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, flash, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, dtcm, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, d2_sram1, 2U), hephaestus::hal::sdio_error::unsupported);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, d3_sram4, 2U), hephaestus::hal::sdio_error::unsupported);

    // Invalid parameters.
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, nullptr, 4U), hephaestus::hal::sdio_error::bus_error);
    EXPECT_EQ(sdmmc.idma_write_blocks(0U, buf.data(), 0U), hephaestus::hal::sdio_error::bus_error);
    EXPECT_EQ(sdmmc.idma_read_blocks(0U, buf.data(), 65536U),
              hephaestus::hal::sdio_error::bus_error);

    EXPECT_TRUE(sim.bus.trace().empty());
    EXPECT_TRUE(sim.cache.ops().empty());
    EXPECT_EQ(sdmmc.idma_transfer_count(), 0U);
}

TEST(SdDriverTest, H7MultiBlockIdmaErrorAbortAndRecovery)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    desc.cmd_timeout_polls = 16U;
    desc.data_timeout_polls = 16U;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    h7_sdmmc_sim_card card(sim.bus, desc.sdmmc_base);
    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);
    sdmmc.set_rca(card.card_rca);

    alignas(32) std::array<std::uint8_t, 2048U> buf{};

    // 1. Out-of-range R1 on CMD18 must use legal CMD13+CMDSTOP (never illegal CMD12 in tran)
    //    and preserve R1 error bits cleanly.
    card.reset_log();
    card.next_r1_error = 1U << 31U; // OUT_OF_RANGE
    card.r1_error_on_cmd = 18U;
    EXPECT_EQ(sdmmc.idma_read_blocks(0xFFFFFFFFU, buf.data(), 4U),
              hephaestus::hal::sdio_error::bus_error);
    EXPECT_EQ(sdmmc.response(0U) & (1U << 31U), 1U << 31U);
    EXPECT_FALSE(card.card_saw_illegal_cmd);
    ASSERT_EQ(card.cmd_count(), 2U);
    EXPECT_EQ(card.cmd_at(1U).cmd, 13U);
    EXPECT_TRUE(card.cmd_at(1U).cmd_stop);

    // 2. Out-of-range R1 on CMD25 must likewise use CMD13+CMDSTOP and avoid device_owned wedge.
    card.reset_log();
    card.next_r1_error = 1U << 31U;
    card.r1_error_on_cmd = 25U;
    EXPECT_EQ(sdmmc.idma_write_blocks(0xFFFFFFFFU, buf.data(), 4U),
              hephaestus::hal::sdio_error::bus_error);
    EXPECT_FALSE(card.card_saw_illegal_cmd);
    ASSERT_EQ(card.cmd_count(), 2U);
    EXPECT_EQ(card.cmd_at(1U).cmd, 13U);
    EXPECT_TRUE(card.cmd_at(1U).cmd_stop);

    // 3. CMD18 CTIMEOUT followed by CMD12+CMDSTOP + CSR clear CMD13 allows immediate valid write.
    card.next_cmd_timeout_mask = (1U << 18U);
    EXPECT_EQ(sdmmc.idma_read_blocks(64U, buf.data(), 4U), hephaestus::hal::sdio_error::timeout);
    EXPECT_FALSE(card.card_saw_illegal_cmd);
    EXPECT_EQ(sdmmc.idma_write_blocks(64U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);

    // 4. IDMATE during multi-block read returns bus_error and recovers cleanly.
    card.inject_next_idmate = true;
    EXPECT_EQ(sdmmc.idma_read_blocks(64U, buf.data(), 4U), hephaestus::hal::sdio_error::bus_error);
    EXPECT_EQ(sdmmc.idma_read_blocks(64U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);

    // 5. Stuck DPSMACT latches m_idma_held -> device_owned until abort_transfer succeeds.
    card.hold_dpsmact = true;
    EXPECT_EQ(sdmmc.idma_read_blocks(64U, buf.data(), 4U),
              hephaestus::hal::sdio_error::device_owned);
    sim.cache.clear();
    EXPECT_EQ(sdmmc.idma_write_blocks(64U, buf.data(), 4U),
              hephaestus::hal::sdio_error::device_owned);
    EXPECT_TRUE(sim.cache.ops().empty());
    card.hold_dpsmact = false;
    sdmmc.abort_transfer();
    EXPECT_FALSE(sdmmc.dma_failed_need_retry());
    EXPECT_EQ(sdmmc.idma_read_blocks(64U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);
}

TEST(SdDriverTest, H7IdmaInteropSingleMultiPolledNoLeak)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    auto desc = hephaestus::drivers::k_stm32h743_sdmmc_desc;
    desc.cmd_timeout_polls = 64U;
    desc.data_timeout_polls = 64U;
    sim.bus.add_window(desc.sdmmc_base, 0x100U, "SDMMC1");

    h7_sdmmc_sim_card card(sim.bus, desc.sdmmc_base);
    hephaestus::drivers::stm32_sdmmc_h7 sdmmc(desc, env);
    ASSERT_EQ(sdmmc.bringup(), hephaestus::hal::sdio_error::ok);
    sdmmc.set_rca(card.card_rca);

    alignas(32) std::array<std::uint8_t, 4096U> buf{};
    EXPECT_EQ(sdmmc.idma_write_block(10U, buf.data()), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.idma_write_blocks(16U, buf.data(), 8U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.idma_read_block(10U, buf.data()), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.idma_read_blocks(16U, buf.data(), 8U), hephaestus::hal::sdio_error::ok);

    ASSERT_EQ(sdmmc.begin_write_transfer(1024U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(25U, 32U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.complete_write_transfer(buf.data(), 2U), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(sdmmc.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r),
              hephaestus::hal::sdio_error::ok);
    sdmmc.finish_transfer();

    EXPECT_EQ(sdmmc.idma_write_blocks(48U, buf.data(), 4U), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(sdmmc.dma_fallback_count(), 0U);
    EXPECT_EQ(sdmmc.idma_transfer_count(), 5U);
}
