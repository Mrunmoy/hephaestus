// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/watchdog_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

namespace
{

TEST(WatchdogDriverTest, Stm32IwdgInitFeedSyncTimeoutAndValidation)
{
    for (const auto* base_desc :
         {&hephaestus::drivers::k_stm32f407_iwdg_desc, &hephaestus::drivers::k_stm32h743_iwdg_desc})
    {
        hephaestus::sim::sim_environment sim;
        auto desc = *base_desc;
        desc.sync_timeout_us = 20U;
        desc.max_polls = 50U;
        sim.bus.add_window(desc.base, 0x20U, "IWDG");
        // Hardware clears PVU and RVU after 2 SR reads.
        sim.bus.poke32(desc.base, 0x0CU, 0x03U);
        sim.bus.schedule_bits_after_reads(desc.base, 0x0CU, 0U, 0x01U, 2U);
        sim.bus.schedule_bits_after_reads(desc.base, 0x0CU, 0U, 0x02U, 4U);

        auto env = sim.as_env();
        hephaestus::drivers::stm32_iwdg_driver wdt(desc, env);

        EXPECT_EQ(wdt.feed(), hephaestus::hal::error::k_invalid);

        hephaestus::hal::watchdog_config bad_reload{hephaestus::hal::watchdog_prescaler::div32,
                                                    4096U};
        EXPECT_EQ(wdt.init(bad_reload), hephaestus::hal::error::k_invalid);

        hephaestus::hal::watchdog_config ok_cfg{hephaestus::hal::watchdog_prescaler::div64, 1250U};
        EXPECT_EQ(wdt.init(ok_cfg), hephaestus::hal::error::k_ok);
        EXPECT_TRUE(wdt.is_initialized());
        EXPECT_EQ(sim.bus.peek32(desc.base, 0x04U), 4U);    // PR = div64
        EXPECT_EQ(sim.bus.peek32(desc.base, 0x08U), 1250U); // RLR
        EXPECT_EQ(wdt.feed(), hephaestus::hal::error::k_ok);
        EXPECT_EQ(sim.bus.peek32(desc.base, 0x00U), 0xAAAAU);

        // Stuck PVU bit must time out cleanly rather than spinning forever.
        sim.bus.poke32(desc.base, 0x0CU, 0x01U);
        EXPECT_EQ(wdt.init(ok_cfg), hephaestus::hal::error::k_timed_out);
    }
}

TEST(WatchdogDriverTest, Stm32IwdgContentionAndBusFault)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f207_iwdg_desc;
    sim.bus.add_window(desc.base, 0x20U, "IWDG");
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);

    hephaestus::drivers::stm32_iwdg_driver wdt1(desc, env, &ownership, 0U, 1U);
    hephaestus::drivers::stm32_iwdg_driver wdt2(desc, env, &ownership, 0U, 2U);

    hephaestus::hal::watchdog_config cfg{hephaestus::hal::watchdog_prescaler::div16, 100U};
    EXPECT_EQ(wdt1.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(wdt2.init(cfg), hephaestus::hal::error::k_busy);
    EXPECT_EQ(wdt1.release(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(wdt2.init(cfg), hephaestus::hal::error::k_ok);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(wdt2.feed(), hephaestus::hal::error::k_io);
}

TEST(WatchdogDriverTest, ZynqSwdtKeysModeControlRestartStopAndExpiredStatus)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_zynq7000_swdt_desc;
    sim.bus.add_window(desc.base, 0x20U, "SWDT");
    sim.bus.add_window(desc.slcr_base, 0x400U, "SLCR");
    auto env = sim.as_env();

    hephaestus::drivers::zynq_swdt_driver swdt(desc, env);
    hephaestus::hal::watchdog_config bad{hephaestus::hal::watchdog_prescaler::div64, 5000U};
    EXPECT_EQ(swdt.init(bad), hephaestus::hal::error::k_invalid);

    hephaestus::hal::watchdog_config cfg{hephaestus::hal::watchdog_prescaler::div128, 0x321U};
    EXPECT_EQ(swdt.init(cfg, true, true), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(swdt.is_initialized());

    // CONTROL = CKEY (0x248 << 14) | CRV (0x321 << 2) | CLKSEL (2 for /512).
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x04U), (0x248U << 14U) | (0x321U << 2U) | 2U);
    // MODE = ZKEY (0xABC << 12) | IRQLN (3<<7) | reserved[6:4]=0x4 | IRQEN(4) | RSTEN(2) | WDEN(1)
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x00U), (0xABCU << 12U) | (3U << 7U) | (4U << 4U) | 7U);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x08U), 0x1999U);

    sim.bus.poke32(desc.base, 0x0CU, 1U);
    EXPECT_TRUE(swdt.is_expired());
    sim.bus.poke32(desc.base, 0x0CU, 0U);
    EXPECT_FALSE(swdt.is_expired());

    EXPECT_EQ(swdt.feed(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(swdt.stop(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x00U), (0xABCU << 12U));
    EXPECT_FALSE(swdt.is_initialized());
}

} // namespace
