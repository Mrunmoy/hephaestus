// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rtc.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class rtc_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- Init ----

// ── cases ────────────────────────────────────────────────────
TEST_F(rtc_test, init_lsi_records_clock_source)
{
    hephaestus::hal::rtc_init(hephaestus::hal::rtc_clock_source::lsi);

    ASSERT_EQ(hephaestus::test::g_rtc_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_init_calls[0].clock_source,
              static_cast<std::uint8_t>(hephaestus::hal::rtc_clock_source::lsi));
}

TEST_F(rtc_test, init_lse_records_clock_source)
{
    hephaestus::hal::rtc_init(hephaestus::hal::rtc_clock_source::lse);

    ASSERT_EQ(hephaestus::test::g_rtc_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_init_calls[0].clock_source,
              static_cast<std::uint8_t>(hephaestus::hal::rtc_clock_source::lse));
}

// ---- Set/Get Time ----

TEST_F(rtc_test, set_time_records_values)
{
    hephaestus::hal::rtc_time t;
    t.hours = 14;
    t.minutes = 30;
    t.seconds = 45;

    hephaestus::hal::rtc_set_time(t);

    ASSERT_EQ(hephaestus::test::g_rtc_set_time_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_time_calls[0].hours, 14u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_time_calls[0].minutes, 30u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_time_calls[0].seconds, 45u);
}

TEST_F(rtc_test, get_time_returns_set_values)
{
    hephaestus::hal::rtc_time t_set;
    t_set.hours = 23;
    t_set.minutes = 59;
    t_set.seconds = 58;
    hephaestus::hal::rtc_set_time(t_set);

    hephaestus::hal::rtc_time t_get;
    hephaestus::hal::rtc_get_time(t_get);

    EXPECT_EQ(t_get.hours, 23u);
    EXPECT_EQ(t_get.minutes, 59u);
    EXPECT_EQ(t_get.seconds, 58u);
}

TEST_F(rtc_test, get_time_returns_defaults_before_set)
{
    hephaestus::hal::rtc_time t;
    hephaestus::hal::rtc_get_time(t);

    EXPECT_EQ(t.hours, 0u);
    EXPECT_EQ(t.minutes, 0u);
    EXPECT_EQ(t.seconds, 0u);
}

TEST_F(rtc_test, set_time_midnight)
{
    hephaestus::hal::rtc_time t;
    t.hours = 0;
    t.minutes = 0;
    t.seconds = 0;

    hephaestus::hal::rtc_set_time(t);

    hephaestus::hal::rtc_time t_get;
    hephaestus::hal::rtc_get_time(t_get);

    EXPECT_EQ(t_get.hours, 0u);
    EXPECT_EQ(t_get.minutes, 0u);
    EXPECT_EQ(t_get.seconds, 0u);
}

// ---- Set/Get Date ----

TEST_F(rtc_test, set_date_records_values)
{
    hephaestus::hal::rtc_date d;
    d.year = 26;
    d.month = 3;
    d.day = 6;
    d.weekday = 5; // Friday

    hephaestus::hal::rtc_set_date(d);

    ASSERT_EQ(hephaestus::test::g_rtc_set_date_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_date_calls[0].year, 26u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_date_calls[0].month, 3u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_date_calls[0].day, 6u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_date_calls[0].weekday, 5u);
}

TEST_F(rtc_test, get_date_returns_set_values)
{
    hephaestus::hal::rtc_date d_set;
    d_set.year = 99;
    d_set.month = 12;
    d_set.day = 31;
    d_set.weekday = 7; // Sunday
    hephaestus::hal::rtc_set_date(d_set);

    hephaestus::hal::rtc_date d_get;
    hephaestus::hal::rtc_get_date(d_get);

    EXPECT_EQ(d_get.year, 99u);
    EXPECT_EQ(d_get.month, 12u);
    EXPECT_EQ(d_get.day, 31u);
    EXPECT_EQ(d_get.weekday, 7u);
}

TEST_F(rtc_test, get_date_returns_defaults_before_set)
{
    hephaestus::hal::rtc_date d;
    hephaestus::hal::rtc_get_date(d);

    EXPECT_EQ(d.year, 0u);
    EXPECT_EQ(d.month, 1u);
    EXPECT_EQ(d.day, 1u);
    EXPECT_EQ(d.weekday, 1u);
}

// ---- Alarm ----

TEST_F(rtc_test, set_alarm_records_config)
{
    hephaestus::hal::rtc_alarm_config cfg;
    cfg.hours = 7;
    cfg.minutes = 30;
    cfg.seconds = 0;
    cfg.mask_hours = false;
    cfg.mask_minutes = false;
    cfg.mask_seconds = false;
    cfg.mask_date = true;

    bool fired = false;
    auto cb = [](void* arg) { *static_cast<bool*>(arg) = true; };

    hephaestus::hal::rtc_set_alarm(cfg, cb, &fired);

    ASSERT_EQ(hephaestus::test::g_rtc_alarm_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls[0].hours, 7u);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls[0].minutes, 30u);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls[0].seconds, 0u);
    EXPECT_FALSE(hephaestus::test::g_rtc_alarm_calls[0].mask_hours);
    EXPECT_FALSE(hephaestus::test::g_rtc_alarm_calls[0].mask_minutes);
    EXPECT_FALSE(hephaestus::test::g_rtc_alarm_calls[0].mask_seconds);
    EXPECT_TRUE(hephaestus::test::g_rtc_alarm_calls[0].mask_date);
    EXPECT_NE(hephaestus::test::g_rtc_alarm_calls[0].callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls[0].arg, &fired);
}

TEST_F(rtc_test, set_alarm_every_second)
{
    hephaestus::hal::rtc_alarm_config cfg;
    cfg.hours = 0;
    cfg.minutes = 0;
    cfg.seconds = 0;
    cfg.mask_hours = true;
    cfg.mask_minutes = true;
    cfg.mask_seconds = true;
    cfg.mask_date = true;

    hephaestus::hal::rtc_set_alarm(cfg, nullptr, nullptr);

    ASSERT_EQ(hephaestus::test::g_rtc_alarm_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_rtc_alarm_calls[0].mask_hours);
    EXPECT_TRUE(hephaestus::test::g_rtc_alarm_calls[0].mask_minutes);
    EXPECT_TRUE(hephaestus::test::g_rtc_alarm_calls[0].mask_seconds);
    EXPECT_TRUE(hephaestus::test::g_rtc_alarm_calls[0].mask_date);
}

TEST_F(rtc_test, set_alarm_match_seconds_only)
{
    hephaestus::hal::rtc_alarm_config cfg;
    cfg.hours = 0;
    cfg.minutes = 0;
    cfg.seconds = 30;
    cfg.mask_hours = true;
    cfg.mask_minutes = true;
    cfg.mask_seconds = false;
    cfg.mask_date = true;

    hephaestus::hal::rtc_set_alarm(cfg, nullptr, nullptr);

    ASSERT_EQ(hephaestus::test::g_rtc_alarm_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_rtc_alarm_calls[0].mask_seconds);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls[0].seconds, 30u);
}

TEST_F(rtc_test, cancel_alarm_increments_count)
{
    hephaestus::hal::rtc_cancel_alarm();
    hephaestus::hal::rtc_cancel_alarm();

    EXPECT_EQ(hephaestus::test::g_rtc_cancel_alarm_count, 2u);
}

// ---- IsReady ----

TEST_F(rtc_test, is_ready_returns_true_by_default)
{
    EXPECT_TRUE(hephaestus::hal::rtc_is_ready());
}

TEST_F(rtc_test, is_ready_returns_injected_value)
{
    hephaestus::test::g_rtc_ready = false;
    EXPECT_FALSE(hephaestus::hal::rtc_is_ready());
}

// ---- Multiple operations ----

TEST_F(rtc_test, set_time_multiple_times)
{
    hephaestus::hal::rtc_time t1;
    t1.hours = 1;
    t1.minutes = 2;
    t1.seconds = 3;
    hephaestus::hal::rtc_set_time(t1);

    hephaestus::hal::rtc_time t2;
    t2.hours = 10;
    t2.minutes = 20;
    t2.seconds = 30;
    hephaestus::hal::rtc_set_time(t2);

    ASSERT_EQ(hephaestus::test::g_rtc_set_time_calls.size(), 2u);

    hephaestus::hal::rtc_time t_get;
    hephaestus::hal::rtc_get_time(t_get);
    EXPECT_EQ(t_get.hours, 10u);
    EXPECT_EQ(t_get.minutes, 20u);
    EXPECT_EQ(t_get.seconds, 30u);
}

TEST_F(rtc_test, set_date_multiple_times)
{
    hephaestus::hal::rtc_date d1;
    d1.year = 25;
    d1.month = 1;
    d1.day = 1;
    d1.weekday = 3;
    hephaestus::hal::rtc_set_date(d1);

    hephaestus::hal::rtc_date d2;
    d2.year = 26;
    d2.month = 6;
    d2.day = 15;
    d2.weekday = 1;
    hephaestus::hal::rtc_set_date(d2);

    ASSERT_EQ(hephaestus::test::g_rtc_set_date_calls.size(), 2u);

    hephaestus::hal::rtc_date d_get;
    hephaestus::hal::rtc_get_date(d_get);
    EXPECT_EQ(d_get.year, 26u);
    EXPECT_EQ(d_get.month, 6u);
}

TEST_F(rtc_test, init_then_set_time_then_alarm)
{
    hephaestus::hal::rtc_init(hephaestus::hal::rtc_clock_source::lsi);

    hephaestus::hal::rtc_time t;
    t.hours = 12;
    t.minutes = 0;
    t.seconds = 0;
    hephaestus::hal::rtc_set_time(t);

    hephaestus::hal::rtc_alarm_config cfg;
    cfg.hours = 12;
    cfg.minutes = 0;
    cfg.seconds = 5;
    cfg.mask_hours = false;
    cfg.mask_minutes = false;
    cfg.mask_seconds = false;
    cfg.mask_date = true;
    hephaestus::hal::rtc_set_alarm(cfg, nullptr, nullptr);

    EXPECT_EQ(hephaestus::test::g_rtc_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_set_time_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rtc_alarm_calls.size(), 1u);
}
