// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/timer.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class timer_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- Init ----

// ── cases ────────────────────────────────────────────────────
TEST_F(timer_test, init_records_config)
{
    hephaestus::hal::timer_config config{};
    config.id = hephaestus::hal::timer_id::tim6;
    config.prescaler = 83;
    config.period = 999;
    config.auto_reload = true;
    config.one_pulse = false;

    hephaestus::hal::timer_init(config);

    ASSERT_EQ(hephaestus::test::g_timer_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_timer_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim6));
    EXPECT_EQ(hephaestus::test::g_timer_init_calls[0].prescaler, 83u);
    EXPECT_EQ(hephaestus::test::g_timer_init_calls[0].period, 999u);
    EXPECT_TRUE(hephaestus::test::g_timer_init_calls[0].auto_reload);
    EXPECT_FALSE(hephaestus::test::g_timer_init_calls[0].one_pulse);
}

TEST_F(timer_test, init_one_pulse_mode)
{
    hephaestus::hal::timer_config config{};
    config.id = hephaestus::hal::timer_id::tim7;
    config.prescaler = 0;
    config.period = 100;
    config.one_pulse = true;

    hephaestus::hal::timer_init(config);

    ASSERT_EQ(hephaestus::test::g_timer_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_timer_init_calls[0].one_pulse);
}

TEST_F(timer_test, init_invalid_id_ignored)
{
    hephaestus::hal::timer_config config{};
    config.id = static_cast<hephaestus::hal::timer_id>(99);

    hephaestus::hal::timer_init(config);

    EXPECT_EQ(hephaestus::test::g_timer_init_calls.size(), 0u);
}

// ---- Start / Stop ----

TEST_F(timer_test, start_records_callback)
{
    bool called = false;
    auto cb = [](void* arg) { *static_cast<bool*>(arg) = true; };

    hephaestus::hal::timer_start(hephaestus::hal::timer_id::tim6, cb, &called);

    ASSERT_EQ(hephaestus::test::g_timer_start_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_timer_start_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim6));
    EXPECT_TRUE(hephaestus::test::g_timer_start_calls[0].has_callback);
    EXPECT_NE(hephaestus::test::g_timer_callback, nullptr);
}

TEST_F(timer_test, start_with_null_callback)
{
    hephaestus::hal::timer_start(hephaestus::hal::timer_id::tim2, nullptr, nullptr);

    ASSERT_EQ(hephaestus::test::g_timer_start_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_timer_start_calls[0].has_callback);
}

TEST_F(timer_test, start_invalid_id_ignored)
{
    hephaestus::hal::timer_start(static_cast<hephaestus::hal::timer_id>(99), nullptr, nullptr);

    EXPECT_EQ(hephaestus::test::g_timer_start_calls.size(), 0u);
}

TEST_F(timer_test, stop_increments_count)
{
    hephaestus::hal::timer_stop(hephaestus::hal::timer_id::tim6);

    EXPECT_EQ(hephaestus::test::g_timer_stop_count, 1u);
}

TEST_F(timer_test, stop_clears_callback)
{
    auto cb = [](void*) {};
    hephaestus::hal::timer_start(hephaestus::hal::timer_id::tim6, cb, nullptr);
    EXPECT_NE(hephaestus::test::g_timer_callback, nullptr);

    hephaestus::hal::timer_stop(hephaestus::hal::timer_id::tim6);
    EXPECT_EQ(hephaestus::test::g_timer_callback, nullptr);
}

TEST_F(timer_test, stop_invalid_id_ignored)
{
    hephaestus::hal::timer_stop(static_cast<hephaestus::hal::timer_id>(99));

    EXPECT_EQ(hephaestus::test::g_timer_stop_count, 0u);
}

// ---- Counter access ----

TEST_F(timer_test, get_count_returns_value)
{
    hephaestus::test::g_timer_count = 42;
    EXPECT_EQ(hephaestus::hal::timer_get_count(hephaestus::hal::timer_id::tim2), 42u);
}

TEST_F(timer_test, get_count_invalid_id_returns_zero)
{
    hephaestus::test::g_timer_count = 42;
    EXPECT_EQ(hephaestus::hal::timer_get_count(static_cast<hephaestus::hal::timer_id>(99)), 0u);
}

TEST_F(timer_test, set_count_updates_value)
{
    hephaestus::hal::timer_set_count(hephaestus::hal::timer_id::tim2, 1000);
    EXPECT_EQ(hephaestus::test::g_timer_set_count_val, 1000u);
    EXPECT_EQ(hephaestus::test::g_timer_count, 1000u);
}

TEST_F(timer_test, set_count_invalid_id_ignored)
{
    hephaestus::hal::timer_set_count(static_cast<hephaestus::hal::timer_id>(99), 1000);
    EXPECT_EQ(hephaestus::test::g_timer_set_count_val, 0u);
}

// ---- Period / Prescaler update ----

TEST_F(timer_test, set_period_records_value)
{
    hephaestus::hal::timer_set_period(hephaestus::hal::timer_id::tim3, 4999);
    EXPECT_EQ(hephaestus::test::g_timer_set_period_val, 4999u);
}

TEST_F(timer_test, set_period_invalid_id_ignored)
{
    hephaestus::hal::timer_set_period(static_cast<hephaestus::hal::timer_id>(99), 4999);
    EXPECT_EQ(hephaestus::test::g_timer_set_period_val, 0u);
}

TEST_F(timer_test, set_prescaler_records_value)
{
    hephaestus::hal::timer_set_prescaler(hephaestus::hal::timer_id::tim4, 167);
    EXPECT_EQ(hephaestus::test::g_timer_set_prescaler_val, 167u);
}

TEST_F(timer_test, set_prescaler_invalid_id_ignored)
{
    hephaestus::hal::timer_set_prescaler(static_cast<hephaestus::hal::timer_id>(99), 167);
    EXPECT_EQ(hephaestus::test::g_timer_set_prescaler_val, 0u);
}

TEST_F(timer_test, set_trgo_records_update_mode)
{
    hephaestus::hal::timer_set_trgo(hephaestus::hal::timer_id::tim3,
                                    hephaestus::hal::timer_trgo::update);
    ASSERT_EQ(hephaestus::test::g_timer_trgo_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_timer_trgo_calls[0],
              static_cast<std::uint8_t>(hephaestus::hal::timer_trgo::update));
}

// ---- PWM ----

TEST_F(timer_test, pwm_init_records_config)
{
    hephaestus::hal::pwm_config config{};
    config.id = hephaestus::hal::timer_id::tim3;
    config.channel = hephaestus::hal::timer_channel::ch1;
    config.prescaler = 83;
    config.period = 999;
    config.duty = 500;
    config.active_high = true;

    hephaestus::hal::timer_pwm_init(config);

    ASSERT_EQ(hephaestus::test::g_pwm_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_pwm_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim3));
    EXPECT_EQ(hephaestus::test::g_pwm_init_calls[0].channel,
              static_cast<std::uint8_t>(hephaestus::hal::timer_channel::ch1));
    EXPECT_EQ(hephaestus::test::g_pwm_init_calls[0].prescaler, 83u);
    EXPECT_EQ(hephaestus::test::g_pwm_init_calls[0].period, 999u);
    EXPECT_EQ(hephaestus::test::g_pwm_init_calls[0].duty, 500u);
    EXPECT_TRUE(hephaestus::test::g_pwm_init_calls[0].active_high);
}

TEST_F(timer_test, pwm_init_invalid_id_ignored)
{
    hephaestus::hal::pwm_config config{};
    config.id = static_cast<hephaestus::hal::timer_id>(99);

    hephaestus::hal::timer_pwm_init(config);

    EXPECT_EQ(hephaestus::test::g_pwm_init_calls.size(), 0u);
}

TEST_F(timer_test, pwm_start_records_action)
{
    hephaestus::hal::timer_pwm_start(hephaestus::hal::timer_id::tim3,
                                     hephaestus::hal::timer_channel::ch2);

    ASSERT_EQ(hephaestus::test::g_pwm_channel_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_pwm_channel_actions[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim3));
    EXPECT_EQ(hephaestus::test::g_pwm_channel_actions[0].channel,
              static_cast<std::uint8_t>(hephaestus::hal::timer_channel::ch2));
    EXPECT_TRUE(hephaestus::test::g_pwm_channel_actions[0].start);
}

TEST_F(timer_test, pwm_stop_records_action)
{
    hephaestus::hal::timer_pwm_stop(hephaestus::hal::timer_id::tim4,
                                    hephaestus::hal::timer_channel::ch3);

    ASSERT_EQ(hephaestus::test::g_pwm_channel_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_pwm_channel_actions[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim4));
    EXPECT_EQ(hephaestus::test::g_pwm_channel_actions[0].channel,
              static_cast<std::uint8_t>(hephaestus::hal::timer_channel::ch3));
    EXPECT_FALSE(hephaestus::test::g_pwm_channel_actions[0].start);
}

TEST_F(timer_test, pwm_start_invalid_id_ignored)
{
    hephaestus::hal::timer_pwm_start(static_cast<hephaestus::hal::timer_id>(99),
                                     hephaestus::hal::timer_channel::ch1);

    EXPECT_EQ(hephaestus::test::g_pwm_channel_actions.size(), 0u);
}

TEST_F(timer_test, pwm_set_duty_records_value)
{
    hephaestus::hal::timer_pwm_set_duty(hephaestus::hal::timer_id::tim2,
                                        hephaestus::hal::timer_channel::ch4, 750);

    ASSERT_EQ(hephaestus::test::g_pwm_set_duty_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_pwm_set_duty_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim2));
    EXPECT_EQ(hephaestus::test::g_pwm_set_duty_calls[0].channel,
              static_cast<std::uint8_t>(hephaestus::hal::timer_channel::ch4));
    EXPECT_EQ(hephaestus::test::g_pwm_set_duty_calls[0].duty, 750u);
}

TEST_F(timer_test, pwm_set_duty_invalid_id_ignored)
{
    hephaestus::hal::timer_pwm_set_duty(static_cast<hephaestus::hal::timer_id>(99),
                                        hephaestus::hal::timer_channel::ch1, 100);

    EXPECT_EQ(hephaestus::test::g_pwm_set_duty_calls.size(), 0u);
}

// ---- Microsecond delay ----

TEST_F(timer_test, delay_us_records_value)
{
    hephaestus::hal::timer_delay_us(1000);
    EXPECT_EQ(hephaestus::test::g_timer_delay_us_value, 1000u);
}

TEST_F(timer_test, delay_us_zero)
{
    hephaestus::hal::timer_delay_us(0);
    EXPECT_EQ(hephaestus::test::g_timer_delay_us_value, 0u);
}

// ---- RCC clock enable/disable ----

TEST_F(timer_test, rcc_enable_records_timer_id)
{
    hephaestus::hal::rcc_enable_timer_clock(hephaestus::hal::timer_id::tim2);
    hephaestus::hal::rcc_enable_timer_clock(hephaestus::hal::timer_id::tim7);

    ASSERT_EQ(hephaestus::test::g_timer_rcc_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_timer_rcc_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim2));
    EXPECT_TRUE(hephaestus::test::g_timer_rcc_calls[0].enable);
    EXPECT_EQ(hephaestus::test::g_timer_rcc_calls[1].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim7));
    EXPECT_TRUE(hephaestus::test::g_timer_rcc_calls[1].enable);
}

TEST_F(timer_test, rcc_disable_records_timer_id)
{
    hephaestus::hal::rcc_disable_timer_clock(hephaestus::hal::timer_id::tim5);

    ASSERT_EQ(hephaestus::test::g_timer_rcc_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_timer_rcc_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim5));
    EXPECT_FALSE(hephaestus::test::g_timer_rcc_calls[0].enable);
}

TEST_F(timer_test, rcc_enable_invalid_id_ignored)
{
    hephaestus::hal::rcc_enable_timer_clock(static_cast<hephaestus::hal::timer_id>(99));

    EXPECT_EQ(hephaestus::test::g_timer_rcc_calls.size(), 0u);
}

TEST_F(timer_test, rcc_disable_invalid_id_ignored)
{
    hephaestus::hal::rcc_disable_timer_clock(static_cast<hephaestus::hal::timer_id>(99));

    EXPECT_EQ(hephaestus::test::g_timer_rcc_calls.size(), 0u);
}

// ---- Multiple inits ----

TEST_F(timer_test, multiple_timer_inits)
{
    hephaestus::hal::timer_config c1{};
    c1.id = hephaestus::hal::timer_id::tim6;
    c1.prescaler = 83;
    c1.period = 999;

    hephaestus::hal::timer_config c2{};
    c2.id = hephaestus::hal::timer_id::tim7;
    c2.prescaler = 83;
    c2.period = 0xFFFF;

    hephaestus::hal::timer_init(c1);
    hephaestus::hal::timer_init(c2);

    ASSERT_EQ(hephaestus::test::g_timer_init_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_timer_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim6));
    EXPECT_EQ(hephaestus::test::g_timer_init_calls[1].id,
              static_cast<std::uint8_t>(hephaestus::hal::timer_id::tim7));
}

// ---- PWM start then stop sequence ----

TEST_F(timer_test, pwm_start_stop_sequence)
{
    hephaestus::hal::timer_pwm_start(hephaestus::hal::timer_id::tim3,
                                     hephaestus::hal::timer_channel::ch1);
    hephaestus::hal::timer_pwm_stop(hephaestus::hal::timer_id::tim3,
                                    hephaestus::hal::timer_channel::ch1);

    ASSERT_EQ(hephaestus::test::g_pwm_channel_actions.size(), 2u);
    EXPECT_TRUE(hephaestus::test::g_pwm_channel_actions[0].start);
    EXPECT_FALSE(hephaestus::test::g_pwm_channel_actions[1].start);
}
