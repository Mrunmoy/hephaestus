// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/timer_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <thread>

namespace
{

void attach_stm32_timers(hephaestus::sim::sim_environment& sim,
                         const hephaestus::drivers::stm32_timer_descriptor& desc)
{
    for (const auto& inst : desc.instances)
    {
        sim.bus.add_window(inst.base, 0x60U, "STM32_TIM");
        sim.bus.set_register_rule(inst.base, 0x10U,
                                  hephaestus::sim::register_rule{0U, 0U, 0U, 0x1FFFU});
    }
}

TEST(TimerDriverTest, Stm32BasicTimerRejectsPwmAndEnforces16Vs32BitBounds)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32h743_timer_desc;
    attach_stm32_timers(sim, desc);
    auto env = sim.as_env();

    hephaestus::drivers::stm32_timer_driver tim(desc, env);

    // 32-bit TIM5 accepts full 32-bit period.
    hephaestus::hal::timer_config cfg5{hephaestus::hal::timer_id::tim5, 199U, 0x01000000U, true,
                                       false};
    EXPECT_EQ(tim.init(cfg5), hephaestus::hal::error::k_ok);
    EXPECT_EQ(tim.set_trgo(hephaestus::hal::timer_id::tim5, hephaestus::hal::timer_trgo::update),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.instances[3].base, 0x04U) & 0x70U, (2U << 4U)); // MMS=010

    // 16-bit TIM3 rejects > 0xFFFF period.
    hephaestus::hal::timer_config cfg3{hephaestus::hal::timer_id::tim3, 9U, 70000U, true, false};
    EXPECT_EQ(tim.init(cfg3), hephaestus::hal::error::k_invalid);

    // Basic timers TIM6/TIM7 must reject PWM instead of writing reserved offsets.
    hephaestus::hal::pwm_config bad_pwm{hephaestus::hal::timer_id::tim6,
                                        hephaestus::hal::timer_channel::ch1,
                                        0U,
                                        1000U,
                                        500U,
                                        true};
    EXPECT_EQ(tim.pwm_init(bad_pwm), hephaestus::hal::error::k_no_sys);
    EXPECT_EQ(tim.pwm_start(hephaestus::hal::timer_id::tim7, hephaestus::hal::timer_channel::ch1),
              hephaestus::hal::error::k_no_sys);

    // TIM4 PWM configures CCMR2, CCR3, CCER active-low, and starts counter.
    hephaestus::hal::pwm_config ok_pwm{hephaestus::hal::timer_id::tim4,
                                       hephaestus::hal::timer_channel::ch3,
                                       41U,
                                       1000U,
                                       250U,
                                       false};
    EXPECT_EQ(tim.pwm_init(ok_pwm), hephaestus::hal::error::k_ok);
    EXPECT_EQ(tim.pwm_start(hephaestus::hal::timer_id::tim4, hephaestus::hal::timer_channel::ch3),
              hephaestus::hal::error::k_ok);
    const std::uintptr_t tim4_base = desc.instances[2].base;
    EXPECT_NE(sim.bus.peek32(tim4_base, 0x1CU) & 0x68U, 0U);      // CCMR2 CH3
    EXPECT_EQ(sim.bus.peek32(tim4_base, 0x3CU), 250U);            // CCR3
    EXPECT_NE(sim.bus.peek32(tim4_base, 0x20U) & (3U << 8U), 0U); // CC3E | CC3P
}

TEST(TimerDriverTest, Stm32IrqDispatchDelayTimeoutAndConcurrency)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_timer_desc;
    attach_stm32_timers(sim, desc);
    auto env = sim.as_env();

    hephaestus::drivers::stm32_timer_driver tim(desc, env);
    // Re-init after prior ARPE=1 and non-zero CNT must clear ARPE before ARR and reset CNT.
    sim.bus.poke32(desc.instances[0].base, 0x00U, (1U << 7U));
    sim.bus.poke32(desc.instances[0].base, 0x24U, 0x1234U);
    sim.bus.clear_trace();
    hephaestus::hal::timer_config cfg{hephaestus::hal::timer_id::tim2, 83U, 1000U, true, false};
    ASSERT_EQ(tim.init(cfg), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.instances[0].base, 0x24U), 0U);
    bool saw_arpe_cleared_before_arr = false;
    bool saw_arr_write = false;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == desc.instances[0].base && rec.offset == 0x00U &&
            !saw_arr_write && ((rec.value & (1U << 7U)) == 0U))
        {
            saw_arpe_cleared_before_arr = true;
        }
        if (rec.is_write && rec.base == desc.instances[0].base && rec.offset == 0x2CU)
        {
            saw_arr_write = true;
        }
    }
    EXPECT_TRUE(saw_arpe_cleared_before_arr);

    std::atomic<int> hits{0};
    ASSERT_EQ(tim.start(
                  hephaestus::hal::timer_id::tim2,
                  [](void* arg) { static_cast<std::atomic<int>*>(arg)->fetch_add(1); }, &hits),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(desc.instances[0].irq_id));

    sim.bus.poke32(desc.instances[0].base, 0x10U, 1U); // UIF
    EXPECT_TRUE(tim.handle_irq(hephaestus::hal::timer_id::tim2));
    EXPECT_EQ(hits.load(), 1);
    EXPECT_EQ(sim.bus.peek32(desc.instances[0].base, 0x10U) & 1U, 0U);

    // Concurrent IRQ + stop stress.
    std::thread irq_thread(
        [&]()
        {
            for (int i = 0; i < 200; ++i)
            {
                sim.bus.poke32(desc.instances[0].base, 0x10U, 1U);
                (void)tim.handle_irq(hephaestus::hal::timer_id::tim2);
            }
        });
    for (int i = 0; i < 50; ++i)
    {
        EXPECT_EQ(tim.stop(hephaestus::hal::timer_id::tim2), hephaestus::hal::error::k_ok);
        EXPECT_EQ(tim.start(hephaestus::hal::timer_id::tim2, nullptr, nullptr),
                  hephaestus::hal::error::k_ok);
    }
    irq_thread.join();

    // delay_us stall detection if TIM7 CNT remains stuck at 0.
    EXPECT_EQ(tim.delay_us(hephaestus::hal::timer_id::tim7, 10U, 20U),
              hephaestus::hal::error::k_timed_out);

    // Advancing CNT lets delay_us succeed.
    sim.bus.set_read_hook(desc.instances[5].base,
                          [](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          { return (offset == 0x24U) ? 100U : stored; });
    EXPECT_EQ(tim.delay_us(hephaestus::hal::timer_id::tim7, 50U, 100U),
              hephaestus::hal::error::k_ok);
}

TEST(TimerDriverTest, Stm32DelayUsConfigures1MHzTimebaseAndStopsCounter)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_timer_desc;
    attach_stm32_timers(sim, desc);
    const std::uintptr_t tim7_base = desc.instances[5].base;
    sim.clocks.set_clock_hz(desc.instances[5].clock_token, 84000000U);
    std::uint32_t cnt = 0U;
    sim.bus.set_read_hook(tim7_base,
                          [&](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          {
                              if (offset == 0x24U)
                              {
                                  cnt += 25U;
                                  return cnt;
                              }
                              return stored;
                          });

    auto env = sim.as_env();
    hephaestus::drivers::stm32_timer_driver tim(desc, env);
    EXPECT_EQ(tim.delay_us(hephaestus::hal::timer_id::tim7, 50U, 100U),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.instances[5].clock_token));
    EXPECT_EQ(sim.bus.peek32(tim7_base, 0x28U), 83U);
    EXPECT_EQ(sim.bus.peek32(tim7_base, 0x2CU), 0xFFFFU);
    EXPECT_EQ(sim.bus.peek32(tim7_base, 0x00U) & 1U, 0U);
}

TEST(TimerDriverTest, ZynqTtcIntervalOnePulsePwmAndClockQueriedDelay)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_zynq7000_ttc_desc;
    sim.bus.add_window(0xF8001000U, 0x80U, "TTC0");
    sim.bus.add_window(0xF8002000U, 0x80U, "TTC1");
    sim.clocks.set_clock_hz(desc.instances[5].clock_token, 108333333U);
    auto env = sim.as_env();

    hephaestus::drivers::zynq_ttc_driver ttc(desc, env);
    hephaestus::hal::timer_config cfg{hephaestus::hal::timer_id::tim3, 15U, 2500U, true, true};
    ASSERT_EQ(ttc.init(cfg), hephaestus::hal::error::k_ok);

    int hits = 0;
    ASSERT_EQ(
        ttc.start(
            hephaestus::hal::timer_id::tim3, [](void* arg) { ++*static_cast<int*>(arg); }, &hits),
        hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(43U));

    // Clear-on-read ISR hook on TTC0.
    sim.bus.poke32(0xF8001000U, 0x58U, 1U); // ISR ch1
    EXPECT_TRUE(ttc.handle_irq_by_id(43U));
    EXPECT_EQ(hits, 1);
    EXPECT_FALSE(sim.irqs.is_enabled(43U)); // one_pulse auto-disarmed

    // PWM via MATCH_1 + active wave.
    hephaestus::hal::pwm_config pwm{hephaestus::hal::timer_id::tim2,
                                    hephaestus::hal::timer_channel::ch1,
                                    3U,
                                    1000U,
                                    400U,
                                    true};
    EXPECT_EQ(ttc.pwm_init(pwm), hephaestus::hal::error::k_ok);
    EXPECT_EQ(ttc.pwm_start(hephaestus::hal::timer_id::tim2, hephaestus::hal::timer_channel::ch1),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0xF8001000U, 0x30U), 400U); // MATCH_1_0

    // Delay fails cleanly if clock_hz == 0, succeeds once counter advances.
    sim.clocks.set_clock_hz(desc.instances[5].clock_token, 0U);
    EXPECT_EQ(ttc.delay_us(hephaestus::hal::timer_id::tim7, 10U, 16U),
              hephaestus::hal::error::k_invalid);

    sim.clocks.set_clock_hz(desc.instances[5].clock_token, 108333333U);
    std::uint32_t cnt = 0U;
    sim.bus.set_read_hook(0xF8002000U,
                          [&](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          {
                              if (offset == 0x20U) // COUNT_VALUE ch2 (TIM7)
                              {
                                  cnt += 50U;
                                  return cnt & 0xFFFFU;
                              }
                              return stored;
                          });
    EXPECT_EQ(ttc.delay_us(hephaestus::hal::timer_id::tim7, 100U, 1000U),
              hephaestus::hal::error::k_ok);
}

TEST(TimerDriverTest, ZynqGlobalTimerAtomic64RolloverAndValidation)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(hephaestus::drivers::zynq_global_timer_driver::k_default_base, 0x20U,
                       "GLOBAL_TIMER");
    auto env = sim.as_env();

    hephaestus::drivers::zynq_global_timer_driver gt(env);
    EXPECT_EQ(gt.init(500000U), hephaestus::hal::error::k_invalid); // < 1 MHz
    EXPECT_FALSE(gt.is_ready());

    // Exact 1 MHz mode (<= 256 MHz exact MHz): prescaler = 199 -> 1 tick == 1 us.
    EXPECT_EQ(gt.init(200000000U), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(gt.is_ready());
    EXPECT_EQ(sim.bus.peek32(gt.k_default_base, 0x08U), (199U << 8U) | 1U);

    // Simulate 32-bit rollover mid-read: HI1=0 -> LO=0xFFFFFFFF -> HI2=1 -> retry -> HI=1, LO=3.
    std::uint32_t hi_reads = 0U;
    std::uint32_t lo_reads = 0U;
    sim.bus.set_read_hook(gt.k_default_base,
                          [&](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          {
                              if (offset == 0x04U)
                              {
                                  ++hi_reads;
                                  return (hi_reads == 1U) ? 0U : 1U;
                              }
                              if (offset == 0x00U)
                              {
                                  ++lo_reads;
                                  return (lo_reads == 1U) ? 0xFFFFFFFFU : 3U;
                              }
                              return stored;
                          });
    const std::uint64_t t_exact = gt.now_us();
    EXPECT_EQ(t_exact, (1ULL << 32U) + 3ULL);
    EXPECT_EQ(gt.deinit(), hephaestus::hal::error::k_ok);
    EXPECT_FALSE(gt.is_ready());

    // PYNQ-Z2 325 MHz mode: 8-bit prescaler saturates at 255 (/256 -> 1.26953125 MHz),
    // so ticks_to_us() must scale raw ticks into true microseconds instead of returning raw ticks.
    sim.bus.set_read_hook(gt.k_default_base, nullptr);
    EXPECT_EQ(gt.init(325000000U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(gt.k_default_base, 0x08U), (255U << 8U) | 1U);
    sim.bus.poke32(gt.k_default_base, 0x04U, 0U);
    sim.bus.poke32(gt.k_default_base, 0x00U, 12696U);
    EXPECT_EQ(gt.now_us(), 10000ULL);
    EXPECT_EQ(gt.now_us_32(), 10000U);

    // Rollover at 325 MHz: HI=1, LO=3 -> exact scaled microseconds without 64-bit overflow.
    sim.bus.poke32(gt.k_default_base, 0x04U, 1U);
    sim.bus.poke32(gt.k_default_base, 0x00U, 3U);
    EXPECT_EQ(gt.now_us(), 3383112703ULL);
    EXPECT_EQ(gt.deinit(), hephaestus::hal::error::k_ok);
}

} // namespace
