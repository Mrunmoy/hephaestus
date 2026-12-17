// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/flash_driver.hpp"
#include "hephaestus/drivers/spi_driver.hpp"
#include "hephaestus/drivers/stm32f746_memory.hpp"
#include "hephaestus/drivers/stm32f7_clock_tree.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{

namespace drv = hephaestus::drivers;
namespace hal = hephaestus::hal;
using hephaestus::sim::access_record;

// ── Clock tree solver ────────────────────────────────────────

TEST(Stm32f7ClockTree, NucleoDefaultSolvesTo216MhzWithOverdriveAnd7WaitStates)
{
    drv::stm32f7_clock_plan plan{};
    ASSERT_EQ(drv::stm32f7_solve_clock_tree(drv::stm32f7_clock_config{}, plan), hal::error::k_ok);
    EXPECT_EQ(plan.vco_hz, 432000000U);
    EXPECT_EQ(plan.sysclk_hz, 216000000U);
    EXPECT_EQ(plan.hclk_hz, 216000000U);
    EXPECT_EQ(plan.pclk1_hz, 54000000U);
    EXPECT_EQ(plan.pclk2_hz, 108000000U);
    EXPECT_EQ(plan.tim1_hz, 108000000U);
    EXPECT_EQ(plan.tim2_hz, 216000000U);
    EXPECT_EQ(plan.pll48_hz, 48000000U);
    EXPECT_EQ(plan.flash_latency, 7U);
    EXPECT_TRUE(plan.needs_overdrive);
    // M=4, N=216, P=2 (field 0), SRC=HSE, Q=9.
    EXPECT_EQ(plan.pllcfgr, 4U | (216U << 6U) | (1U << 22U) | (9U << 24U));
    // HPRE=/1, PPRE1=/4 (0b101), PPRE2=/2 (0b100).
    EXPECT_EQ(plan.cfgr_prescalers, (0x5U << 10U) | (0x4U << 13U));
    EXPECT_EQ(plan.flash_acr, 7U | (1U << 8U) | (1U << 9U));
}

TEST(Stm32f7ClockTree, HsiAt96MhzNeedsNoOverdriveAndThreeWaitStates)
{
    drv::stm32f7_clock_config cfg{};
    cfg.source = drv::stm32f7_pll_source::hsi;
    cfg.pllm = 8U;
    cfg.plln = 192U;
    cfg.pllp = 4U;
    cfg.pllq = 8U;
    cfg.apb1_div = 2U;
    cfg.apb2_div = 1U;
    cfg.enable_overdrive = false;
    drv::stm32f7_clock_plan plan{};
    ASSERT_EQ(drv::stm32f7_solve_clock_tree(cfg, plan), hal::error::k_ok);
    EXPECT_EQ(plan.sysclk_hz, 96000000U);
    EXPECT_EQ(plan.pclk2_hz, 96000000U);
    EXPECT_EQ(plan.tim2_hz, 96000000U); // APB2 prescaler 1: timers run at PCLK2.
    EXPECT_EQ(plan.flash_latency, 3U);
    EXPECT_FALSE(plan.needs_overdrive);
    EXPECT_EQ(plan.pllcfgr & (1U << 22U), 0U);
    EXPECT_EQ((plan.pllcfgr >> 16U) & 0x3U, 1U); // P=4
}

TEST(Stm32f7ClockTree, RejectsOutOfRangeConfigurations)
{
    drv::stm32f7_clock_plan plan{};
    auto expect_invalid = [&](const drv::stm32f7_clock_config& cfg)
    {
        EXPECT_EQ(drv::stm32f7_solve_clock_tree(cfg, plan), hal::error::k_invalid);
        EXPECT_EQ(plan.sysclk_hz, 0U);
    };
    drv::stm32f7_clock_config cfg{};
    cfg.enable_overdrive = false; // 216 MHz needs over-drive.
    expect_invalid(cfg);
    cfg = {};
    cfg.apb1_div = 2U; // PCLK1 108 MHz > 54 MHz.
    expect_invalid(cfg);
    cfg = {};
    cfg.apb2_div = 1U; // PCLK2 216 MHz > 108 MHz.
    expect_invalid(cfg);
    cfg = {};
    cfg.pllm = 2U; // VCO input 4 MHz > 2.1 MHz.
    expect_invalid(cfg);
    cfg = {};
    cfg.plln = 432U; // VCO 864 MHz.
    expect_invalid(cfg);
    cfg = {};
    cfg.pllp = 3U;
    expect_invalid(cfg);
    cfg = {};
    cfg.pllq = 1U;
    expect_invalid(cfg);
    cfg = {};
    cfg.ahb_div = 3U;
    expect_invalid(cfg);
    cfg = {};
    cfg.hse_bypass = false;
    cfg.hse_hz = 30000000U; // Crystal above 26 MHz.
    cfg.pllm = 15U;
    expect_invalid(cfg);
    cfg = {};
    cfg.pllm = 3U; // 8 MHz / 3 is not an integer VCO input.
    expect_invalid(cfg);
    cfg = {};
    cfg.plln = 200U;
    cfg.pllp = 2U; // 200 MHz SYSCLK is valid with over-drive...
    EXPECT_EQ(drv::stm32f7_solve_clock_tree(cfg, plan), hal::error::k_ok);
    EXPECT_EQ(plan.flash_latency, 6U);
}

// ── Clock tree apply against a register model ────────────────

struct f7_clock_sim
{
    hephaestus::sim::sim_environment sim;
    drv::stm32f7_clock_regs regs{};
    bool pll_locks{true};
    bool overdrive_ready{true};

    f7_clock_sim()
    {
        sim.bus.add_window(regs.rcc_base, 0x100U, "RCC_F7");
        sim.bus.add_window(regs.pwr_base, 0x10U, "PWR_F7");
        sim.bus.add_window(regs.flash_base, 0x20U, "FLASH_F7");
        // Reset state: HSI on and ready, SYSCLK = HSI, PLLCFGR reset value.
        sim.bus.poke32(regs.rcc_base, 0x00U, 0x3U);
        sim.bus.poke32(regs.rcc_base, 0x04U, 0x24003010U);
        sim.bus.set_write_hook(
            regs.rcc_base,
            [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                reg_word = val;
                if (off == 0x00U)
                {
                    std::uint32_t rdy = 0U;
                    rdy |= ((val & 1U) != 0U) ? (1U << 1U) : 0U;
                    rdy |= ((val & (1U << 16U)) != 0U) ? (1U << 17U) : 0U;
                    rdy |= (pll_locks && (val & (1U << 24U)) != 0U) ? (1U << 25U) : 0U;
                    reg_word = (val & ~((1U << 1U) | (1U << 17U) | (1U << 25U))) | rdy;
                }
                if (off == 0x08U)
                {
                    reg_word = (val & ~0xCU) | ((val & 0x3U) << 2U);
                }
            });
        sim.bus.set_write_hook(regs.pwr_base,
                               [this](std::uint32_t off, std::uint32_t val, std::uint32_t& word)
                               {
                                   word = val;
                                   if (off == 0x00U && overdrive_ready)
                                   {
                                       std::uint32_t csr = 0U;
                                       csr |= ((val & (1U << 16U)) != 0U) ? (1U << 16U) : 0U;
                                       csr |= ((val & (1U << 17U)) != 0U) ? (1U << 17U) : 0U;
                                       sim.bus.poke32(regs.pwr_base, 0x04U, csr);
                                   }
                               });
    }

    [[nodiscard]] std::int32_t apply(
        const drv::stm32f7_clock_config& cfg, drv::stm32f7_clock_plan& plan,
        hephaestus::core::execution_domain domain = hephaestus::core::execution_domain::bare_metal)
    {
        return drv::stm32f7_apply_clock_tree(sim.bus, sim.clock, domain, cfg, plan, regs, 1000U,
                                             1000U);
    }

    [[nodiscard]] std::size_t first_write(std::uintptr_t base, std::uint32_t off,
                                          std::uint32_t mask) const
    {
        const std::vector<access_record> trace = sim.bus.trace();
        for (std::size_t i = 0U; i < trace.size(); ++i)
        {
            if (trace[i].is_write && trace[i].base == base && trace[i].offset == off &&
                (trace[i].value & mask) != 0U)
            {
                return i;
            }
        }
        return trace.size();
    }
};

TEST(Stm32f7ClockTree, ApplyFollowsOverdriveAndLatencyOrdering)
{
    f7_clock_sim s;
    drv::stm32f7_clock_plan plan{};
    ASSERT_EQ(s.apply(drv::stm32f7_clock_config{}, plan), hal::error::k_ok);
    EXPECT_EQ(plan.sysclk_hz, 216000000U);

    const std::uint32_t cr = s.sim.bus.peek32(s.regs.rcc_base, 0x00U);
    EXPECT_NE(cr & (1U << 18U), 0U); // HSEBYP
    EXPECT_NE(cr & (1U << 25U), 0U); // PLLRDY
    EXPECT_EQ(s.sim.bus.peek32(s.regs.rcc_base, 0x04U), plan.pllcfgr);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.rcc_base, 0x08U) & 0xFU, 0xAU);      // SW = SWS = PLL
    EXPECT_NE(s.sim.bus.peek32(s.regs.rcc_base, 0x40U) & (1U << 28U), 0U); // PWREN
    const std::uint32_t pwr_cr1 = s.sim.bus.peek32(s.regs.pwr_base, 0x00U);
    EXPECT_EQ(pwr_cr1 & (0x3U << 14U), 0x3U << 14U);
    EXPECT_NE(pwr_cr1 & (1U << 16U), 0U);
    EXPECT_NE(pwr_cr1 & (1U << 17U), 0U);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.flash_base, 0x00U), plan.flash_acr);

    // PWREN before any PWR access; PLLON after PLLCFGR; ODEN before ODSWEN; latency raised
    // before SW = PLL.
    const std::size_t pwren = s.first_write(s.regs.rcc_base, 0x40U, 1U << 28U);
    const std::size_t vos = s.first_write(s.regs.pwr_base, 0x00U, 0x3U << 14U);
    const std::size_t pllcfgr = s.first_write(s.regs.rcc_base, 0x04U, 0xFFFFFFFFU);
    const std::size_t pllon = s.first_write(s.regs.rcc_base, 0x00U, 1U << 24U);
    const std::size_t oden = s.first_write(s.regs.pwr_base, 0x00U, 1U << 16U);
    const std::size_t odswen = s.first_write(s.regs.pwr_base, 0x00U, 1U << 17U);
    const std::size_t latency = s.first_write(s.regs.flash_base, 0x00U, 0xFU);
    const std::size_t sw = s.first_write(s.regs.rcc_base, 0x08U, 0x2U);
    EXPECT_LT(pwren, vos);
    EXPECT_LT(pllcfgr, pllon);
    EXPECT_LT(pllon, oden);
    EXPECT_LT(oden, odswen);
    EXPECT_LT(odswen, latency);
    EXPECT_LT(latency, sw);
}

TEST(Stm32f7ClockTree, ApplyLowersLatencyOnlyAfterTheSwitch)
{
    f7_clock_sim s;
    s.sim.bus.poke32(s.regs.flash_base, 0x00U, 7U); // Previously at 216 MHz latency.
    drv::stm32f7_clock_config cfg{};
    cfg.source = drv::stm32f7_pll_source::hsi;
    cfg.pllm = 16U;
    cfg.plln = 192U;
    cfg.pllp = 4U;
    cfg.pllq = 4U;
    cfg.apb1_div = 1U;
    cfg.apb2_div = 1U;
    cfg.enable_overdrive = false;
    drv::stm32f7_clock_plan plan{};
    ASSERT_EQ(s.apply(cfg, plan), hal::error::k_ok);
    EXPECT_EQ(plan.sysclk_hz, 48000000U);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.flash_base, 0x00U) & 0xFU, 1U);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.pwr_base, 0x00U) & (1U << 16U), 0U); // No over-drive.
    const std::size_t sw = s.first_write(s.regs.rcc_base, 0x08U, 0x2U);
    const std::size_t latency = s.first_write(s.regs.flash_base, 0x00U, 0xFFFFFFFFU);
    EXPECT_LT(sw, latency);
}

TEST(Stm32f7ClockTree, ApplyTimesOutAndStaysOnHsiWhenPllNeverLocks)
{
    f7_clock_sim s;
    s.pll_locks = false;
    drv::stm32f7_clock_plan plan{};
    EXPECT_EQ(s.apply(drv::stm32f7_clock_config{}, plan), hal::error::k_timed_out);
    EXPECT_EQ(plan.sysclk_hz, 0U);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.rcc_base, 0x00U) & (1U << 24U), 0U); // PLLON cleared
    EXPECT_EQ(s.sim.bus.peek32(s.regs.rcc_base, 0x08U) & 0x3U, 0U);        // Still HSI
    EXPECT_EQ(s.sim.bus.peek32(s.regs.flash_base, 0x00U), 0U);             // Latency untouched
}

TEST(Stm32f7ClockTree, ApplyTimesOutWhenOverdriveNeverReady)
{
    f7_clock_sim s;
    s.overdrive_ready = false;
    drv::stm32f7_clock_plan plan{};
    EXPECT_EQ(s.apply(drv::stm32f7_clock_config{}, plan), hal::error::k_timed_out);
    EXPECT_EQ(s.sim.bus.peek32(s.regs.rcc_base, 0x08U) & 0x3U, 0U);
}

TEST(Stm32f7ClockTree, ApplyLeavesThePllBeforeReprogrammingIt)
{
    f7_clock_sim s;
    drv::stm32f7_clock_plan plan{};
    ASSERT_EQ(s.apply(drv::stm32f7_clock_config{}, plan), hal::error::k_ok);
    s.sim.bus.clear_trace();
    ASSERT_EQ(s.apply(drv::stm32f7_clock_config{}, plan), hal::error::k_ok);
    const std::vector<access_record> trace = s.sim.bus.trace();
    std::size_t to_hsi = trace.size();
    std::size_t pll_off = trace.size();
    std::size_t pllcfgr = trace.size();
    for (std::size_t i = 0U; i < trace.size(); ++i)
    {
        const access_record& r = trace[i];
        if (!r.is_write || r.base != s.regs.rcc_base)
        {
            continue;
        }
        if (to_hsi == trace.size() && r.offset == 0x08U && (r.value & 0x3U) == 0U)
        {
            to_hsi = i;
        }
        if (pll_off == trace.size() && r.offset == 0x00U && (r.value & (1U << 24U)) == 0U)
        {
            pll_off = i;
        }
        if (pllcfgr == trace.size() && r.offset == 0x04U)
        {
            pllcfgr = i;
        }
    }
    EXPECT_LT(to_hsi, pll_off);
    EXPECT_LT(pll_off, pllcfgr);
}

TEST(Stm32f7ClockTree, ApplyRejectsUserspaceAndInvalidConfigWithoutTouchingRegisters)
{
    f7_clock_sim s;
    drv::stm32f7_clock_plan plan{};
    EXPECT_EQ(s.apply(drv::stm32f7_clock_config{}, plan,
                      hephaestus::core::execution_domain::authorized_userspace),
              hal::error::k_perm);
    drv::stm32f7_clock_config bad{};
    bad.apb1_div = 1U;
    EXPECT_EQ(s.apply(bad, plan), hal::error::k_invalid);
    for (const access_record& r : s.sim.bus.trace())
    {
        EXPECT_FALSE(r.is_write);
    }
}

// ── Memory topology ──────────────────────────────────────────

TEST(Stm32f746Memory, ReachabilityAndCacheabilityFollowTheBusMatrix)
{
    using drv::stm32f7_bus_master;
    EXPECT_FALSE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x00000100U, 64U, false));
    EXPECT_TRUE(drv::stm32f746_dma_reachable(stm32f7_bus_master::cpu, 0x00000100U, 64U, true));
    EXPECT_TRUE(
        drv::stm32f746_dma_reachable(stm32f7_bus_master::dma1, 0x20000000U, 0x10000U, true));
    EXPECT_TRUE(
        drv::stm32f746_dma_reachable(stm32f7_bus_master::eth_dma, 0x2004C000U, 0x4000U, true));
    EXPECT_FALSE(
        drv::stm32f746_dma_reachable(stm32f7_bus_master::eth_dma, 0x2004C000U, 0x4001U, true));
    EXPECT_TRUE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x08000000U, 4U, false));
    EXPECT_FALSE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x08000000U, 4U, true));
    EXPECT_FALSE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma1, 0x40024000U, 4U, true));
    EXPECT_TRUE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x40024000U, 4U, true));
    EXPECT_FALSE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x20050000U, 4U, true));
    EXPECT_FALSE(drv::stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x20000000U, 0U, true));

    EXPECT_FALSE(drv::stm32f746_needs_cache_maintenance(0x20000000U, 0x10000U));
    EXPECT_TRUE(drv::stm32f746_needs_cache_maintenance(0x20010000U, 0x3C000U));
    EXPECT_TRUE(drv::stm32f746_needs_cache_maintenance(0x2004C000U, 32U));
    EXPECT_TRUE(drv::stm32f746_needs_cache_maintenance(0x08000000U, 32U));

    EXPECT_TRUE(drv::stm32f746_dma_buffer_line_safe(0x20000004U, 6U)); // DTCM: no constraint
    EXPECT_TRUE(drv::stm32f746_dma_buffer_line_safe(0x20010020U, 64U));
    EXPECT_FALSE(drv::stm32f746_dma_buffer_line_safe(0x20010010U, 64U));
    EXPECT_FALSE(drv::stm32f746_dma_buffer_line_safe(0x20010000U, 48U));
    EXPECT_FALSE(drv::stm32f746_dma_buffer_line_safe(0x30000000U, 32U));

    // Regions are sorted and disjoint so lookup is unambiguous.
    for (std::size_t i = 1U; i < drv::k_stm32f746_memory_regions.size(); ++i)
    {
        const auto& prev = drv::k_stm32f746_memory_regions[i - 1U];
        EXPECT_LE(prev.base + prev.size, drv::k_stm32f746_memory_regions[i].base);
    }
}

// ── RCC F7 table ─────────────────────────────────────────────

TEST(Stm32f746Rcc, EnablesF7OnlyPeripheralsAtTheirRm0385Bits)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = drv::k_stm32f746_rcc_desc;
    sim.bus.add_window(desc.base, 0x100U, "RCC_F7");
    std::uint32_t sysclk = 216000000U;
    std::uint32_t apb1 = 54000000U;
    std::uint32_t apb2 = 108000000U;
    drv::stm32_rcc_clock_gate rcc(desc, sim.bus, sim.irq_guard, &sysclk, &apb1, &apb2);

    struct expectation
    {
        std::uint32_t token;
        std::uint32_t enr;
        std::uint32_t bit;
    };
    const std::array<expectation, 14U> cases{{
        {drv::clock_token_gpio(hal::gpio_port::K), 0x30U, 10U},
        {drv::make_clock_token(drv::clock_domain_id::eth, 0U), 0x30U, 25U},
        {drv::make_clock_token(drv::clock_domain_id::eth, 2U), 0x30U, 27U},
        {drv::clock_token_spi(hal::spi_id::spi4), 0x44U, 13U},
        {drv::clock_token_spi(hal::spi_id::spi6), 0x44U, 21U},
        {drv::clock_token_i2c(hal::i2c_id::i2c4), 0x40U, 24U},
        {drv::make_clock_token(drv::clock_domain_id::can, 1U), 0x40U, 26U},
        {drv::make_clock_token(drv::clock_domain_id::dac), 0x40U, 29U},
        {drv::make_clock_token(drv::clock_domain_id::wwdg), 0x40U, 11U},
        {drv::make_clock_token(drv::clock_domain_id::syscfg), 0x44U, 14U},
        {drv::make_clock_token(drv::clock_domain_id::sdio), 0x44U, 11U},
        {drv::make_clock_token(drv::clock_domain_id::qspi), 0x38U, 1U},
        {drv::clock_token_stm32_tim(1U), 0x44U, 0U},
        {drv::clock_token_stm32_tim(14U), 0x40U, 8U},
    }};
    for (const expectation& c : cases)
    {
        sim.bus.poke32(desc.base, c.enr, 0U);
        EXPECT_EQ(rcc.enable_peripheral(c.token), hal::error::k_ok) << std::hex << c.token;
        EXPECT_EQ(sim.bus.peek32(desc.base, c.enr), 1U << c.bit) << std::hex << c.token;
    }

    EXPECT_EQ(rcc.peripheral_clock_hz(drv::clock_token_stm32_tim(1U)), 216000000U);
    EXPECT_EQ(rcc.peripheral_clock_hz(drv::clock_token_stm32_tim(5U)), 108000000U);
    EXPECT_EQ(rcc.peripheral_clock_hz(drv::clock_token_uart(hal::uart_id::usart3)), 54000000U);
    EXPECT_EQ(rcc.peripheral_clock_hz(drv::clock_token_spi(hal::spi_id::spi1)), 108000000U);
}

TEST(Stm32f746Rcc, EthernetSubClocksHaveNoResetBit)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = drv::k_stm32f746_rcc_desc;
    sim.bus.add_window(desc.base, 0x100U, "RCC_F7");
    std::uint32_t sysclk = 216000000U;
    std::uint32_t apb1 = 54000000U;
    std::uint32_t apb2 = 108000000U;
    drv::stm32_rcc_clock_gate rcc(desc, sim.bus, sim.irq_guard, &sysclk, &apb1, &apb2);
    sim.bus.clear_trace();
    // AHB1RSTR bits 26..28 are reserved (RM0385 §5.3.4): MACTX/MACRX/MACPTP cannot be reset.
    for (std::uint8_t i = 1U; i <= 3U; ++i)
    {
        EXPECT_EQ(rcc.reset_peripheral(drv::make_clock_token(drv::clock_domain_id::eth, i)),
                  hal::error::k_no_sys);
    }
    EXPECT_TRUE(sim.bus.trace().empty());
    EXPECT_EQ(rcc.reset_peripheral(drv::make_clock_token(drv::clock_domain_id::eth, 0U)),
              hal::error::k_ok);
    ASSERT_EQ(sim.bus.trace().size(), 4U); // AHB1RSTR bit 25 set then cleared (two RMWs).
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x10U), 0U);
}

// ── SPI v2 (F7) ──────────────────────────────────────────────

struct f7_spi_bench
{
    hephaestus::sim::sim_environment sim;
    hephaestus::core::environment env{sim.as_env()};
    std::uintptr_t base{drv::k_stm32f746_spi_desc.instances[3].base};
    std::vector<access_record> dr_writes;

    f7_spi_bench()
    {
        sim.bus.add_window(base, 0x30U, "SPI4");
        sim.bus.poke32(base, 0x08U, (1U << 1U) | (1U << 0U)); // TXE | RXNE
    }

    [[nodiscard]] std::vector<access_record> dr_accesses() const
    {
        std::vector<access_record> out;
        for (const access_record& r : sim.bus.trace())
        {
            if (r.base == base && r.offset == 0x0CU)
            {
                out.push_back(r);
            }
        }
        return out;
    }
};

TEST(Stm32f746Spi, EightBitFramesUseByteAccessAndFrxth)
{
    f7_spi_bench b;
    drv::stm32_spi spi(drv::k_stm32f746_spi_desc, b.env);
    hal::spi_config cfg{};
    cfg.id = hal::spi_id::spi4;
    ASSERT_EQ(spi.init(cfg), hal::error::k_ok);
    const std::uint32_t cr1 = b.sim.bus.peek32(b.base, 0x00U);
    const std::uint32_t cr2 = b.sim.bus.peek32(b.base, 0x04U);
    EXPECT_EQ(cr1 & (1U << 11U), 0U); // CRCL, not DFF, on F7: never set by the driver.
    EXPECT_EQ((cr2 >> 8U) & 0xFU, 7U);
    EXPECT_NE(cr2 & (1U << 12U), 0U);

    b.sim.bus.clear_trace();
    const std::array<std::uint8_t, 2U> tx{0x5AU, 0xA5U};
    std::array<std::uint8_t, 2U> rx{};
    ASSERT_EQ(spi.transfer(cfg.id, tx.data(), rx.data(), tx.size(), 1000U, 100U), hal::error::k_ok);
    const std::vector<access_record> dr = b.dr_accesses();
    ASSERT_EQ(dr.size(), 4U);
    for (const access_record& r : dr)
    {
        EXPECT_EQ(r.width, 8U);
    }
    EXPECT_EQ(dr[0].value & 0xFFU, 0x5AU);
}

TEST(Stm32f746Spi, SixteenBitFramesUseHalfwordAccessAndRefuseByteDma)
{
    f7_spi_bench b;
    drv::stm32_spi spi(drv::k_stm32f746_spi_desc, b.env);
    hal::spi_config cfg{};
    cfg.id = hal::spi_id::spi4;
    cfg.data_size = hal::spi_data_size::bits16;
    ASSERT_EQ(spi.init(cfg), hal::error::k_ok);
    const std::uint32_t cr2 = b.sim.bus.peek32(b.base, 0x04U);
    EXPECT_EQ((cr2 >> 8U) & 0xFU, 15U);
    EXPECT_EQ(cr2 & (1U << 12U), 0U);

    b.sim.bus.clear_trace();
    std::uint8_t rx = 0U;
    const std::uint8_t tx = 0x42U;
    ASSERT_EQ(spi.transfer(cfg.id, &tx, &rx, 1U, 1000U, 100U), hal::error::k_ok);
    for (const access_record& r : b.dr_accesses())
    {
        EXPECT_EQ(r.width, 16U);
    }
    std::array<std::uint8_t, 4U> buf{};
    EXPECT_EQ(spi.transfer_dma(cfg.id, buf.data(), buf.data(), buf.size(), 1000U),
              hal::error::k_no_sys);
}

TEST(Stm32f746Spi, ExposesSixInstancesWhileF4KeepsThree)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    for (const auto& inst : drv::k_stm32f746_spi_desc.instances)
    {
        sim.bus.add_window(inst.base, 0x30U);
    }
    drv::stm32_spi f7(drv::k_stm32f746_spi_desc, env);
    drv::stm32_spi f4(drv::k_stm32f407_spi_desc, env);
    hal::spi_config cfg{};
    cfg.id = hal::spi_id::spi6;
    EXPECT_EQ(f7.init(cfg), hal::error::k_ok);
    EXPECT_EQ(f4.init(cfg), hal::error::k_invalid);
    cfg.id = hal::spi_id::spi3;
    EXPECT_EQ(f4.init(cfg), hal::error::k_ok);
    // F4 keeps 32-bit DR access and DFF.
    sim.bus.clear_trace();
    sim.bus.poke32(drv::k_stm32f407_spi_desc.instances[2].base, 0x08U, 0x3U);
    std::uint8_t rx = 0U;
    const std::uint8_t tx = 1U;
    ASSERT_EQ(f4.transfer(cfg.id, &tx, &rx, 1U, 1000U, 100U), hal::error::k_ok);
    for (const access_record& r : sim.bus.trace())
    {
        if (r.offset == 0x0CU)
        {
            EXPECT_EQ(r.width, 32U);
        }
    }
}

// ── Flash F7 ─────────────────────────────────────────────────

TEST(Stm32f746Flash, SectorMapErrorMaskBarriersAndCacheInvalidation)
{
    hephaestus::sim::sim_environment sim;
    auto env = sim.as_env();
    const auto& desc = drv::k_stm32f746_flash_desc;
    sim.bus.add_window(desc.regs_base, 0x100U, "FLASH_REG_F7");
    sim.bus.add_window(0x080C0000U, 0x100U, "FLASH_S7");
    sim.bus.poke32(desc.regs_base, 0x10U, 1U << 31U);
    sim.bus.set_write_hook(desc.regs_base,
                           [&](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
                           {
                               reg_word = val;
                               if (off == 0x04U && val == 0xCDEF89ABU)
                               {
                                   sim.bus.poke32(desc.regs_base, 0x10U, 0U);
                               }
                               if (off == 0x10U && (val & (1U << 16U)) != 0U)
                               {
                                   sim.bus.poke32(desc.regs_base, 0x0CU, 1U << 0U);
                               }
                           });

    drv::stm32_flash_v1 flash(desc, env);
    ASSERT_EQ(flash.init(), hal::error::k_ok);
    EXPECT_EQ(flash.sector_count(), 8U);
    EXPECT_EQ(flash.sector_info(4U).address, 0x08020000U);
    EXPECT_EQ(flash.sector_info(4U).size, 128U * 1024U);
    EXPECT_EQ(flash.sector_info(7U).address, 0x080C0000U);
    EXPECT_EQ(flash.sector_info(7U).size, 256U * 1024U);
    EXPECT_EQ(flash.erase_range(0x08100000U, 4U), hal::error::k_invalid);
    ASSERT_EQ(flash.unlock(), hal::error::k_ok);

    sim.cache.clear();
    ASSERT_EQ(flash.erase_sector(7U), hal::error::k_ok);
    bool saw_dsb = false;
    bool saw_invalidate = false;
    for (const auto& op : sim.cache.ops())
    {
        using kind = hephaestus::sim::sim_dma_cache_ops::cache_op::kind;
        saw_dsb = saw_dsb || op.type == kind::dsb;
        saw_invalidate = saw_invalidate || (op.type == kind::invalidate && op.addr == 0x080C0000U &&
                                            op.size == 256U * 1024U);
    }
    EXPECT_TRUE(saw_dsb);
    EXPECT_TRUE(saw_invalidate);

    // The M7 by-address ops refuse ranges that are not whole 32-byte lines (and then do
    // nothing), so the invalidate after programming must be widened to whole lines. Flash lines
    // are never dirty, so widening cannot discard data.
    sim.cache.set_maintenance_line_bytes(32U);
    const std::array<std::uint8_t, 8U> payload{1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    struct case_t
    {
        std::uint32_t addr;
        std::uint32_t len;
        std::uintptr_t inv_addr;
        std::size_t inv_size;
    };
    for (const case_t c :
         {case_t{0x080C0000U, 8U, 0x080C0000U, 32U}, case_t{0x080C0024U, 4U, 0x080C0020U, 32U},
          case_t{0x080C003CU, 8U, 0x080C0020U, 64U}})
    {
        sim.cache.clear();
        ASSERT_EQ(flash.program(c.addr, payload.data(), c.len), hal::error::k_ok);
        bool prog_invalidate = false;
        for (const auto& op : sim.cache.ops())
        {
            prog_invalidate =
                prog_invalidate ||
                (op.type == hephaestus::sim::sim_dma_cache_ops::cache_op::kind::invalidate &&
                 op.addr == c.inv_addr && op.size == c.inv_size);
        }
        EXPECT_TRUE(prog_invalidate) << std::hex << c.addr;
    }
    EXPECT_EQ(sim.bus.peek32(0x080C0000U, 0U), 0x04030201U);

    // ERSERR (bit 7) is an F7 error and must fail programming; F4 treats bit 7 as reserved.
    sim.bus.poke32(desc.regs_base, 0x0CU, 1U << 7U);
    EXPECT_EQ(flash.program(0x080C0000U, payload.data(), 4U), hal::error::k_io);
    // OPERR (bit 1) is an F7 error too.
    sim.bus.poke32(desc.regs_base, 0x0CU, 1U << 1U);
    EXPECT_EQ(flash.program(0x080C0000U, payload.data(), 4U), hal::error::k_io);
}

} // namespace
