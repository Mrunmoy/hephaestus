// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/adc_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace
{

class mock_xadc_hooks final : public hephaestus::drivers::zynq_xadc_board_hooks
{
public:
    bool ensure_pl_ready(hephaestus::core::mmio_bus&,
                         hephaestus::core::monotonic_clock&) noexcept override
    {
        ++calls;
        return ready_result;
    }

    bool ready_result{true};
    std::uint32_t calls{0U};
};

} // namespace

TEST(AdcDriverTest, Stm32SingleShotDmaLifecycleAndTimeoutPreservation)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32f407_adc_desc;
    sim.bus.add_window(desc.bases[0U], 0x100U, "ADC1");
    sim.bus.add_window(desc.common_base, 0x20U, "ADC_COM");

    sim.bus.set_write_hook(desc.bases[0U],
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x08U && (val & (1U << 30U)) != 0U) // SWSTART -> EOC
                               {
                                   sim.bus.poke32(desc.bases[0U], 0x00U, 1U << 1U);
                                   sim.bus.poke32(desc.bases[0U], 0x4CU, 0x09ABU);
                               }
                           });

    hephaestus::drivers::stm32_adc_v2 adc(desc, env);

    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    cfg.resolution = hephaestus::hal::adc_resolution::bits10;
    cfg.align = hephaestus::hal::adc_align::left;
    cfg.sample_time = hephaestus::hal::adc_sample_time::cycles144;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);
    const std::uint32_t adc1_tok =
        hephaestus::drivers::clock_token_adc(hephaestus::hal::adc_id::adc1);
    EXPECT_TRUE(sim.clocks.is_enabled(adc1_tok));
    EXPECT_EQ((sim.bus.peek32(desc.bases[0U], 0x04U) >> 24U) & 0x3U, 1U);
    EXPECT_NE(sim.bus.peek32(desc.common_base, 0x04U) & (1U << 23U), 0U); // TSVREFE
    EXPECT_EQ(adc.data_register(hephaestus::hal::adc_id::adc1), 0x4001204CU);

    std::uint16_t sample = 0U;
    ASSERT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 16U, &sample, 100U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sample, 0x09ABU);

    // Invalid parameter & timeout checks preserve *out_value.
    sample = 0x5555U;
    EXPECT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 19U, &sample, 100U),
              hephaestus::hal::error::k_invalid);
    EXPECT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 0U, &sample, 0U),
              hephaestus::hal::error::k_invalid);
    EXPECT_EQ(sample, 0x5555U);

    // Clear SWSTART hook and verify timeout preserves output.
    sim.bus.set_write_hook(desc.bases[0U], nullptr);
    sim.bus.poke32(desc.bases[0U], 0x00U, 0U);
    EXPECT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 1U, &sample, 10U),
              hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(sample, 0x5555U);

    // DMA init, stop (retains EXTSEL/EXTEN), start resume.
    hephaestus::hal::adc_dma_config dcfg{};
    dcfg.id = hephaestus::hal::adc_id::adc1;
    dcfg.channel = 5U;
    dcfg.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    dcfg.edge = hephaestus::hal::adc_trigger_edge::rising;
    ASSERT_EQ(adc.dma_init(dcfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.bases[0U], 0x34U), 5U);
    ASSERT_EQ(adc.dma_stop(hephaestus::hal::adc_id::adc1), hephaestus::hal::error::k_ok);
    const std::uint32_t cr2_stopped = sim.bus.peek32(desc.bases[0U], 0x08U);
    EXPECT_EQ(cr2_stopped & 0x301U, 0U);
    EXPECT_NE((cr2_stopped >> 24U) & 0xFU, 0U); // EXTSEL preserved

    ASSERT_EQ(adc.dma_start(hephaestus::hal::adc_id::adc1), hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(desc.bases[0U], 0x08U) & 0x301U, 0U);
    ASSERT_EQ(adc.deinit(hephaestus::hal::adc_id::adc1), hephaestus::hal::error::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(adc1_tok));
}

TEST(AdcDriverTest, ZynqXadcDrpReadResetTimeoutAndPlGate)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_zynq7000_xadc_desc;
    sim.bus.add_window(desc.xadc_if_base, 0x40U, "XADCIF");

    mock_xadc_hooks hooks;
    sim.bus.poke32(desc.xadc_if_base, 0x0CU, (1U << 10U) | (1U << 8U)); // CFIFOE=1, DFIFOE=1

    std::uint32_t pending_drp = 0U;
    bool cfifo_stalled = false;
    sim.bus.set_write_hook(desc.xadc_if_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x10U && !cfifo_stalled) // CMDFIFO
                               {
                                   const std::uint32_t op = (val >> 26U) & 0xFU;
                                   const std::uint32_t drp_addr = (val >> 16U) & 0xFFU;
                                   if (op == 1U)
                                   {
                                       // Dummy read word pushed immediately, real value queued on
                                       // next NOOP.
                                       pending_drp = (drp_addr == 0x00U)   ? (0x0A12U << 4U)
                                                     : (drp_addr == 0x01U) ? (0x0555U << 4U)
                                                                           : (0x0777U << 4U);
                                       sim.bus.poke32(desc.xadc_if_base, 0x14U, 0xDEAD0000U);
                                       sim.bus.poke32(desc.xadc_if_base, 0x0CU,
                                                      1U << 10U); // DFIFOE=0
                                   }
                                   else if (val == 0U && pending_drp != 0U)
                                   {
                                       sim.bus.poke32(desc.xadc_if_base, 0x14U, pending_drp);
                                       pending_drp = 0U;
                                       sim.bus.poke32(desc.xadc_if_base, 0x0CU, 1U << 10U);
                                   }
                               }
                           });

    sim.bus.set_read_hook(desc.xadc_if_base,
                          [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                          {
                              if (off == 0x14U)
                              {
                                  const std::uint32_t cfifo_bit = cfifo_stalled ? 0U : (1U << 10U);
                                  sim.bus.poke32(desc.xadc_if_base, 0x0CU, cfifo_bit | (1U << 8U));
                              }
                              return stored;
                          });

    hephaestus::drivers::zynq_xadc xadc(desc, env, &hooks);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;

    // PL not ready -> init fails and is_ready stays false.
    hooks.ready_result = false;
    EXPECT_EQ(xadc.init(cfg), hephaestus::hal::error::k_io);
    EXPECT_FALSE(xadc.is_ready());

    // PL ready -> init configures CFG=0x80001114 and succeeds.
    hooks.ready_result = true;
    ASSERT_EQ(xadc.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(xadc.is_ready());
    EXPECT_EQ(sim.bus.peek32(desc.xadc_if_base, 0x00U), 0x80001114U);

    std::uint16_t raw = 0U;
    ASSERT_EQ(xadc.read(hephaestus::hal::adc_id::adc1, 0U, &raw, 100U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(raw, 0x0A12U);

    ASSERT_EQ(xadc.read(hephaestus::hal::adc_id::adc1, 1U, &raw, 100U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(raw, 0x0555U);

    // Invalid channel & CFIFOE stall preserve output.
    raw = 0x333U;
    EXPECT_EQ(xadc.read(hephaestus::hal::adc_id::adc1, 4U, &raw, 100U),
              hephaestus::hal::error::k_invalid);
    cfifo_stalled = true;
    sim.bus.poke32(desc.xadc_if_base, 0x0CU, 1U << 8U); // CFIFOE=0 (full)
    EXPECT_EQ(xadc.read(hephaestus::hal::adc_id::adc1, 0U, &raw, 5U),
              hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(raw, 0x333U);
}

TEST(AdcDriverTest, Stm32h7CalibrationSingleShotAndHonestLimits)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_adc_desc;
    const std::uintptr_t base = desc.bases[0];
    const std::uintptr_t common = desc.common_bases[0];
    sim.bus.add_window(base, 0x80U, "H7ADC1");
    sim.bus.add_window(common, 0x20U, "H7ADC12");

    bool force_ovr = false;
    sim.bus.set_write_hook(
        base,
        [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
        {
            if (off == 0x08U)
            {
                reg_word = val & ~(1U << 31U);
                if ((val & (1U << 0U)) != 0U)
                {
                    sim.bus.poke32(base, 0x00U, 1U << 0U);
                }
                if ((val & (1U << 2U)) != 0U)
                {
                    sim.bus.poke32(base, 0x40U, 0x1234U);
                    sim.bus.poke32(base, 0x00U, force_ovr ? ((1U << 2U) | (1U << 4U)) : (1U << 2U));
                }
            }
            else
            {
                reg_word = val;
            }
        });

    hephaestus::drivers::stm32_adc_h7 adc(desc, env);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    cfg.resolution = hephaestus::hal::adc_resolution::bits6;
    EXPECT_EQ(adc.init(cfg), hephaestus::hal::error::k_no_sys);

    cfg.resolution = hephaestus::hal::adc_resolution::bits12;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(common, 0x08U), 2U << 16U);
    EXPECT_EQ(sim.bus.peek32(base, 0x0CU), 2U << 2U);

    std::uint16_t sample = 0U;
    ASSERT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 3U, &sample, 20U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sample, 0x1234U);
    EXPECT_EQ(sim.bus.peek32(base, 0x1CU), 1U << 3U);
    EXPECT_EQ((sim.bus.peek32(base, 0x30U) >> 6U) & 0x1FU, 3U);

    sample = 0x222U;
    force_ovr = true;
    EXPECT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 3U, &sample, 20U),
              hephaestus::hal::error::k_io);
    EXPECT_EQ(sample, 0x222U);
    EXPECT_EQ(adc.read(hephaestus::hal::adc_id::adc1, 20U, &sample, 20U),
              hephaestus::hal::error::k_invalid);

    hephaestus::hal::adc_dma_config dma{};
    EXPECT_EQ(adc.dma_init(dma), hephaestus::hal::error::k_invalid);

    force_ovr = false;
    ASSERT_EQ(adc.start_continuous(hephaestus::hal::adc_id::adc1, 3U),
              hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(base, 0x0CU) & (1U << 13U), 0U);
    ASSERT_EQ(adc.read_continuous(hephaestus::hal::adc_id::adc1, &sample, 20U),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(adc.stop_continuous(hephaestus::hal::adc_id::adc1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, 0x0CU) & (1U << 13U), 0U);
}

TEST(AdcDriverTest, Stm32h7DmaOneShotUsesDmnGtNotF4Trigger)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_adc_desc;
    const std::uintptr_t base = desc.bases[0];
    sim.bus.add_window(base, 0x80U, "H7ADC1");
    sim.bus.add_window(desc.common_bases[0], 0x20U, "H7ADC12");
    sim.bus.add_window(0x40020400U, 0x100U, "DMA2");
    sim.bus.add_window(0x40020800U, 0x80U, "DMAMUX");
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               if (off == 0x08U)
                               {
                                   reg_word = val & ~(1U << 31U);
                                   if ((val & (1U << 0U)) != 0U)
                                   {
                                       sim.bus.poke32(base, 0x00U, 1U << 0U);
                                   }
                                   if ((val & (1U << 2U)) != 0U)
                                   {
                                       sim.bus.poke32(0x40020400U, 0x10U + 4U * 0x18U, 0U);
                                   }
                               }
                               else
                               {
                                   reg_word = val;
                               }
                           });

    hephaestus::drivers::stm32_dma_v2 dma(hephaestus::drivers::k_stm32h743_dma_desc, env);
    hephaestus::drivers::stm32_adc_h7 adc(desc, env, &dma);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    cfg.resolution = hephaestus::hal::adc_resolution::bits12;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);
    std::array<std::uint16_t, 4U> samples{};
    ASSERT_EQ(adc.transfer_dma(cfg.id, samples.data(), 4U, false, 20U),
              hephaestus::hal::error::k_ok);
    const std::uint32_t cfgr = sim.bus.peek32(base, 0x0CU);
    EXPECT_EQ(cfgr & 3U, 1U);
    EXPECT_EQ(sim.bus.peek32(0x40020800U, (8U + 4U) * 4U) & 0x7FU,
              hephaestus::drivers::k_h7_dmamux_adc1);
}

TEST(AdcDriverTest, Stm32h7TimerDmaUsesTable212AndHalfTransfer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_adc_desc;
    const std::uintptr_t base = desc.bases[0];
    const std::uintptr_t adc3 = desc.bases[2];
    sim.bus.add_window(base, 0x80U, "H7ADC1");
    sim.bus.add_window(adc3, 0x80U, "H7ADC3");
    sim.bus.add_window(desc.common_bases[0], 0x20U, "H7ADC12");
    sim.bus.add_window(desc.common_bases[2], 0x20U, "H7ADC3COM");
    sim.bus.add_window(0x40020400U, 0x100U, "DMA2");
    sim.bus.add_window(0x40020800U, 0x80U, "DMAMUX");
    sim.bus.set_write_hook(adc3,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               if (off == 0x08U)
                               {
                                   reg_word = val & ~(1U << 31U);
                                   if ((val & (1U << 0U)) != 0U)
                                   {
                                       sim.bus.poke32(adc3, 0x00U, 1U << 0U);
                                   }
                               }
                               else
                               {
                                   reg_word = val;
                               }
                           });
    sim.bus.set_write_hook(base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               if (off == 0x08U)
                               {
                                   reg_word = val & ~(1U << 31U);
                                   if ((val & (1U << 0U)) != 0U)
                                   {
                                       sim.bus.poke32(base, 0x00U, 1U << 0U);
                                   }
                               }
                               else
                               {
                                   reg_word = val;
                               }
                           });

    hephaestus::drivers::stm32_dma_v2 dma(hephaestus::drivers::k_stm32h743_dma_desc, env);
    hephaestus::drivers::stm32_adc_h7 adc(desc, env, &dma);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);

    std::array<std::uint16_t, 8U> samples{};
    hephaestus::hal::adc_dma_config trig{};
    trig.id = cfg.id;
    trig.channel = 0U;
    trig.trigger = hephaestus::hal::adc_ext_trigger::tim5_cc1;
    trig.edge = hephaestus::hal::adc_trigger_edge::rising;
    trig.samples = samples.data();
    trig.sample_count = 8U;
    EXPECT_EQ(adc.dma_init(trig), hephaestus::hal::error::k_no_sys);

    hephaestus::hal::adc_config adc3_cfg{};
    adc3_cfg.id = hephaestus::hal::adc_id::adc3;
    ASSERT_EQ(adc.init(adc3_cfg), hephaestus::hal::error::k_ok);
    trig.id = adc3_cfg.id;
    trig.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    trig.edge = hephaestus::hal::adc_trigger_edge::rising;
    ASSERT_EQ(adc.dma_init(trig), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0x40020800U, 14U * 4U), 115U);
    ASSERT_EQ(adc.dma_start(adc3_cfg.id), hephaestus::hal::error::k_ok);
    constexpr std::uint32_t k_stream6_par = 0x10U + (0x18U * 6U) + 0x08U;
    EXPECT_EQ(sim.bus.peek32(0x40020400U, k_stream6_par), 0x58026040U);
    EXPECT_EQ(adc.dma_stop(adc3_cfg.id), hephaestus::hal::error::k_ok);

    trig.id = hephaestus::hal::adc_id::adc1;
    trig.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    trig.edge = hephaestus::hal::adc_trigger_edge::none;
    EXPECT_EQ(adc.dma_init(trig), hephaestus::hal::error::k_invalid);

    trig.edge = hephaestus::hal::adc_trigger_edge::rising;
    ASSERT_EQ(adc.dma_init(trig), hephaestus::hal::error::k_ok);
    const std::uint32_t cfgr = sim.bus.peek32(base, 0x0CU);
    EXPECT_EQ(cfgr & 3U, 3U);
    EXPECT_EQ((cfgr >> 5U) & 0x1FU, 4U);
    EXPECT_EQ((cfgr >> 10U) & 3U, 1U);
    EXPECT_EQ(cfgr & (1U << 13U), 0U);
    EXPECT_EQ(sim.bus.peek32(base, 0x08U) & (1U << 2U), 0U);

    ASSERT_EQ(adc.dma_start(cfg.id), hephaestus::hal::error::k_ok);
    EXPECT_NE(sim.bus.peek32(base, 0x08U) & (1U << 2U), 0U);
    constexpr std::uint32_t k_stream4_cr = 0x10U + (0x18U * 4U);
    const std::uint32_t cr = sim.bus.peek32(0x40020400U, k_stream4_cr);
    EXPECT_NE(cr & (1U << 8U), 0U);
    EXPECT_NE(cr & (1U << 3U), 0U);

    ASSERT_EQ(adc.dma_stop(cfg.id), hephaestus::hal::error::k_ok);
    const std::uint32_t stopped = sim.bus.peek32(base, 0x0CU);
    EXPECT_EQ(stopped & 3U, 0U);
    EXPECT_EQ((stopped >> 10U) & 3U, 0U);
    EXPECT_EQ((stopped >> 5U) & 0x1FU, 4U);
}

TEST(AdcDriverTest, H7DmaStartFaultAfterEnableRetainsTheBuffer)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_adc_desc;
    const std::uintptr_t adc3 = desc.bases[2];
    sim.bus.add_window(adc3, 0x80U, "H7ADC3");
    sim.bus.add_window(desc.common_bases[2], 0x20U, "H7ADC3COM");
    sim.bus.add_window(0x40020400U, 0x100U, "DMA2");
    sim.bus.add_window(0x40020800U, 0x80U, "DMAMUX");
    sim.bus.set_write_hook(adc3,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               if (off == 0x08U)
                               {
                                   reg_word = val & ~(1U << 31U);
                                   if ((val & 1U) != 0U)
                                   {
                                       sim.bus.poke32(adc3, 0x00U, 1U << 0U);
                                   }
                               }
                               else
                               {
                                   reg_word = val;
                               }
                           });

    hephaestus::drivers::stm32_dma_v2 dma(hephaestus::drivers::k_stm32h743_dma_desc, env);
    hephaestus::drivers::stm32_adc_h7 adc(desc, env, &dma);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc3;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);

    alignas(32) std::array<std::uint16_t, 8U> samples{};
    hephaestus::hal::adc_dma_config trig{};
    trig.id = cfg.id;
    trig.channel = 0U;
    trig.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    trig.edge = hephaestus::hal::adc_trigger_edge::rising;
    trig.samples = samples.data();
    trig.sample_count = 8U;
    ASSERT_EQ(adc.dma_init(trig), hephaestus::hal::error::k_ok);

    constexpr std::uint32_t k_stream6_cr = 0x10U + (0x18U * 6U);
    sim.bus.set_write_hook(0x40020400U,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == k_stream6_cr && (val & 1U) != 0U)
                               {
                                   sim.bus.set_force_bus_fault(true);
                               }
                           });
    EXPECT_EQ(adc.dma_start(cfg.id), hephaestus::hal::error::k_device_owned);
    EXPECT_NE(sim.bus.peek32(0x40020400U, k_stream6_cr) & 1U, 0U);
    EXPECT_EQ(adc.dma_start(cfg.id), hephaestus::hal::error::k_device_owned);

    sim.bus.set_force_bus_fault(false);
    sim.bus.clear_bus_fault();
    sim.bus.set_write_hook(0x40020400U, nullptr);
    EXPECT_EQ(dma.stop_stream(hephaestus::hal::dma_controller::dma2,
                              hephaestus::hal::dma_stream::stream6),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0x40020400U, k_stream6_cr) & 1U, 0U);
    EXPECT_EQ(adc.dma_start(cfg.id), hephaestus::hal::error::k_ok);
}

TEST(AdcDriverTest, VrefintEnableIsAdc3OnlyAndSetsCcrBeforeEnable)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = hephaestus::drivers::k_stm32h743_adc_desc;
    hephaestus::drivers::stm32_adc_h7 early(desc, env, nullptr);
    hephaestus::hal::adc_config rejected{};
    rejected.id = hephaestus::hal::adc_id::adc1;
    rejected.enable_vrefint = true;
    EXPECT_EQ(early.init(rejected), hephaestus::hal::error::k_no_sys);

    const std::uintptr_t adc3 = desc.bases[2];
    sim.bus.add_window(adc3, 0x80U, "H7ADC3");
    sim.bus.add_window(desc.common_bases[2], 0x20U, "H7ADC3COM");
    sim.bus.set_write_hook(adc3,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               if (off == 0x08U)
                               {
                                   reg_word = val & ~(1U << 31U);
                                   if ((val & (1U << 0U)) != 0U)
                                   {
                                       sim.bus.poke32(adc3, 0x00U, 1U << 0U);
                                   }
                               }
                               else
                               {
                                   reg_word = val;
                               }
                           });
    hephaestus::drivers::stm32_adc_h7 adc(desc, env, nullptr);
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc3;
    cfg.enable_vrefint = true;
    ASSERT_EQ(adc.init(cfg), hephaestus::hal::error::k_ok);
    const std::uint32_t ccr = sim.bus.peek32(desc.common_bases[2], 0x08U);
    EXPECT_EQ(ccr & (1U << 22U), 1U << 22U);
    EXPECT_EQ((ccr >> 16U) & 3U, 2U);
    EXPECT_NE(sim.bus.peek32(adc3, 0x08U) & 1U, 0U);
}
