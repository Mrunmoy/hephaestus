// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/rtc_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

namespace
{

constexpr std::uint32_t k_rtc_tr = 0x00U;
constexpr std::uint32_t k_rtc_dr = 0x04U;
constexpr std::uint32_t k_rtc_cr = 0x08U;
constexpr std::uint32_t k_rtc_isr = 0x0CU;
constexpr std::uint32_t k_rtc_alrmar = 0x1CU;

constexpr std::uint32_t k_isr_alraf = 1U << 8U;
constexpr std::uint32_t k_isr_init = 1U << 7U;
constexpr std::uint32_t k_isr_initf = 1U << 6U;
constexpr std::uint32_t k_isr_rsf = 1U << 5U;
constexpr std::uint32_t k_isr_alrawf = 1U << 0U;

void attach_rtc_windows(hephaestus::sim::sim_environment& sim,
                        const hephaestus::drivers::stm32_rtc_descriptor& desc)
{
    sim.bus.add_window(desc.rtc_base, 0x80U, "RTC");
    sim.bus.add_window(desc.pwr_base, 0x20U, "PWR");
    sim.bus.add_window(desc.rcc_base, 0x120U, "RCC");
    sim.bus.add_window(desc.exti_base, 0x100U, "EXTI");

    // Simulate LSIRDY/LSERDY ready, INITF ready, RSF ready, ALRAWF ready.
    sim.bus.poke32(desc.rcc_base, 0x74U, (1U << 1U)); // LSIRDY
    sim.bus.poke32(desc.rcc_base, 0x70U, (1U << 1U)); // LSERDY
    sim.bus.poke32(desc.rtc_base, k_rtc_isr, k_isr_initf | k_isr_rsf | k_isr_alrawf);
    // Model rc_w0 on RTC_ISR flags so writing 0 clears bits and writing 1 leaves unchanged.
    sim.bus.set_register_rule(desc.rtc_base, k_rtc_isr,
                              hephaestus::sim::register_rule{k_isr_initf | k_isr_rsf | k_isr_alrawf,
                                                             k_isr_initf | k_isr_alrawf, 0U,
                                                             k_isr_alraf | k_isr_rsf});
    // Hardware sets RSF automatically after calendar registers synchronize (following rc_w0 clear).
    sim.bus.set_write_hook(desc.rtc_base,
                           [](std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)
                           {
                               if (offset == k_rtc_isr)
                               {
                                   // Preserve rc_w0 behavior on ALRAF/RSF, INIT from value, keep
                                   // INITF/ALRAWF, and simulate hardware RSF sync completion.
                                   const std::uint32_t ro_bits =
                                       reg_word & (k_isr_initf | k_isr_alrawf);
                                   const std::uint32_t cur_alraf = reg_word & k_isr_alraf;
                                   const std::uint32_t next_alraf =
                                       ((value & k_isr_alraf) != 0U) ? cur_alraf : 0U;
                                   const std::uint32_t next_init = value & k_isr_init;
                                   reg_word = ro_bits | next_alraf | next_init | k_isr_rsf;
                                   return;
                               }
                               reg_word = value;
                           });
    // Model EXTI pending register W1C.
    sim.bus.set_register_rule(desc.exti_base, desc.exti_pr_offset,
                              hephaestus::sim::register_rule{0U, 0U, (1U << 17U), 0U});
}

TEST(RtcDriverTest, F4AndH7InitCalendarRoundTripAndShadowReadOrder)
{
    for (const auto* desc :
         {&hephaestus::drivers::k_stm32f407_rtc_desc, &hephaestus::drivers::k_stm32h743_rtc_desc})
    {
        hephaestus::sim::sim_environment sim;
        attach_rtc_windows(sim, *desc);
        auto env = sim.as_env();

        hephaestus::drivers::stm32_rtc_driver rtc(*desc, env);
        EXPECT_FALSE(rtc.is_ready());
        EXPECT_EQ(rtc.init(hephaestus::hal::rtc_clock_source::lsi), hephaestus::hal::error::k_ok);
        EXPECT_TRUE(rtc.is_ready());

        hephaestus::hal::rtc_time t_set{23U, 59U, 58U};
        hephaestus::hal::rtc_date d_set{26U, 12U, 31U, 4U};
        EXPECT_EQ(rtc.set_time(t_set), hephaestus::hal::error::k_ok);
        EXPECT_EQ(rtc.set_date(d_set), hephaestus::hal::error::k_ok);

        sim.bus.clear_trace();
        hephaestus::hal::rtc_time t_got{};
        hephaestus::hal::rtc_date d_got{};
        EXPECT_EQ(rtc.get_time(t_got), hephaestus::hal::error::k_ok);
        EXPECT_EQ(rtc.get_date(d_got), hephaestus::hal::error::k_ok);
        EXPECT_EQ(t_got.hours, 23U);
        EXPECT_EQ(t_got.minutes, 59U);
        EXPECT_EQ(t_got.seconds, 58U);
        EXPECT_EQ(d_got.year, 26U);
        EXPECT_EQ(d_got.month, 12U);
        EXPECT_EQ(d_got.day, 31U);
        EXPECT_EQ(d_got.weekday, 4U);

        // Verify ES0182 §2.4.3: get_time() reads RTC_TR followed by RTC_DR to unlock shadows.
        bool saw_tr = false;
        bool saw_dr_after_tr = false;
        for (const auto& rec : sim.bus.trace())
        {
            if (!rec.is_write && rec.base == desc->rtc_base && rec.offset == k_rtc_tr)
            {
                saw_tr = true;
            }
            else if (saw_tr && !rec.is_write && rec.base == desc->rtc_base &&
                     rec.offset == k_rtc_dr)
            {
                saw_dr_after_tr = true;
                break;
            }
        }
        EXPECT_TRUE(saw_dr_after_tr);
    }
}

TEST(RtcDriverTest, AlarmPreservesRsfAndHandlesInterruptSafely)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_rtc_desc;
    attach_rtc_windows(sim, desc);
    auto env = sim.as_env();
    hephaestus::drivers::stm32_rtc_driver rtc(desc, env);

    ASSERT_EQ(rtc.init(hephaestus::hal::rtc_clock_source::lse), hephaestus::hal::error::k_ok);

    struct cb_ctx
    {
        int calls{0};
    } ctx;

    hephaestus::hal::rtc_alarm_config alarm{};
    alarm.hours = 12U;
    alarm.minutes = 30U;
    alarm.seconds = 45U;
    alarm.mask_hours = false;
    alarm.mask_minutes = false;
    alarm.mask_seconds = false;
    alarm.mask_date = true;

    EXPECT_EQ(rtc.set_alarm(
                  alarm, [](void* arg) { ++static_cast<cb_ctx*>(arg)->calls; }, &ctx),
              hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(desc.alarm_irq_id));
    EXPECT_NE(sim.bus.peek32(desc.rtc_base, k_rtc_cr) & (1U << 8U), 0U);
    EXPECT_NE(sim.bus.peek32(desc.rtc_base, k_rtc_alrmar) & (1U << 31U), 0U); // MSK4

    // Trigger alarm + EXTI pending + RSF also set.
    sim.bus.poke32(desc.rtc_base, k_rtc_isr, k_isr_alraf | k_isr_rsf | k_isr_alrawf);
    sim.bus.poke32(desc.exti_base, desc.exti_pr_offset, (1U << 17U));
    EXPECT_TRUE(rtc.handle_alarm_irq());
    EXPECT_EQ(ctx.calls, 1);

    // ALRAF must be cleared while RSF remains preserved (rc_w0 compliance).
    const std::uint32_t isr_after = sim.bus.peek32(desc.rtc_base, k_rtc_isr);
    EXPECT_EQ(isr_after & k_isr_alraf, 0U);
    EXPECT_NE(isr_after & k_isr_rsf, 0U);
    EXPECT_EQ(sim.bus.peek32(desc.exti_base, desc.exti_pr_offset) & (1U << 17U), 0U);

    EXPECT_EQ(rtc.cancel_alarm(), hephaestus::hal::error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(desc.alarm_irq_id));
}

TEST(RtcDriverTest, CalendarValidationTimeoutsAndOwnership)
{
    hephaestus::sim::sim_environment sim;
    auto desc = hephaestus::drivers::k_stm32f207_rtc_desc;
    desc.osc_timeout_us = 20U;
    desc.sync_timeout_us = 20U;
    desc.max_polls = 30U;
    attach_rtc_windows(sim, desc);
    auto env = sim.as_env();

    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);
    hephaestus::drivers::stm32_rtc_driver rtc1(desc, env, &ownership, 0U, 1U);
    hephaestus::drivers::stm32_rtc_driver rtc2(desc, env, &ownership, 0U, 2U);

    ASSERT_EQ(rtc1.init(hephaestus::hal::rtc_clock_source::lsi), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rtc2.init(hephaestus::hal::rtc_clock_source::lsi), hephaestus::hal::error::k_busy);

    // Invalid time / date / alarm bounds.
    EXPECT_EQ(rtc1.set_time({24U, 0U, 0U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_time({0U, 60U, 0U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_time({0U, 0U, 60U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_date({100U, 1U, 1U, 1U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_date({26U, 13U, 1U, 1U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_date({26U, 1U, 0U, 1U}), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rtc1.set_date({26U, 1U, 1U, 8U}), hephaestus::hal::error::k_invalid);

    hephaestus::hal::rtc_alarm_config bad_alarm{25U, 0U, 0U, false, true, true, true};
    EXPECT_EQ(rtc1.set_alarm(bad_alarm, nullptr, nullptr), hephaestus::hal::error::k_invalid);

    // Timeout when INITF never rises.
    sim.bus.poke32(desc.rtc_base, k_rtc_isr, 0U);
    EXPECT_EQ(rtc1.set_time({10U, 20U, 30U}), hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(rtc1.deinit(), hephaestus::hal::error::k_ok);

    // Timeout when LSIRDY never rises.
    sim.bus.poke32(desc.rcc_base, 0x74U, 0U);
    EXPECT_EQ(rtc2.init(hephaestus::hal::rtc_clock_source::lsi),
              hephaestus::hal::error::k_timed_out);
}

} // namespace
