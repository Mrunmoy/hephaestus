// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/watchdog.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class watchdog_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(watchdog_test, init_records_prescaler_and_reload)
{
    hephaestus::hal::watchdog_config config{};
    config.prescaler = hephaestus::hal::watchdog_prescaler::div32;
    config.reload_value = 1000;

    hephaestus::hal::watchdog_init(config);

    ASSERT_EQ(hephaestus::test::g_watchdog_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::watchdog_prescaler::div32));
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].reload_value, 1000);
}

TEST_F(watchdog_test, init_records_div4_prescaler)
{
    hephaestus::hal::watchdog_config config{};
    config.prescaler = hephaestus::hal::watchdog_prescaler::div4;
    config.reload_value = 4095;

    hephaestus::hal::watchdog_init(config);

    ASSERT_EQ(hephaestus::test::g_watchdog_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::watchdog_prescaler::div4));
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].reload_value, 4095);
}

TEST_F(watchdog_test, init_records_div256_prescaler)
{
    hephaestus::hal::watchdog_config config{};
    config.prescaler = hephaestus::hal::watchdog_prescaler::div256;
    config.reload_value = 2048;

    hephaestus::hal::watchdog_init(config);

    ASSERT_EQ(hephaestus::test::g_watchdog_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::watchdog_prescaler::div256));
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].reload_value, 2048);
}

TEST_F(watchdog_test, feed_increments_feed_count)
{
    hephaestus::hal::watchdog_feed();

    EXPECT_EQ(hephaestus::test::g_watchdog_feed_count, 1u);
}

TEST_F(watchdog_test, multiple_feeds_accumulate)
{
    hephaestus::hal::watchdog_feed();
    hephaestus::hal::watchdog_feed();
    hephaestus::hal::watchdog_feed();

    EXPECT_EQ(hephaestus::test::g_watchdog_feed_count, 3u);
}

TEST_F(watchdog_test, feed_count_resets_on_set_up)
{
    // Previous test fed 3 times, but SetUp() should have cleared it
    EXPECT_EQ(hephaestus::test::g_watchdog_feed_count, 0u);
}

TEST_F(watchdog_test, multiple_inits_record_in_order)
{
    hephaestus::hal::watchdog_config config1{};
    config1.prescaler = hephaestus::hal::watchdog_prescaler::div8;
    config1.reload_value = 100;

    hephaestus::hal::watchdog_config config2{};
    config2.prescaler = hephaestus::hal::watchdog_prescaler::div64;
    config2.reload_value = 500;

    hephaestus::hal::watchdog_init(config1);
    hephaestus::hal::watchdog_init(config2);

    ASSERT_EQ(hephaestus::test::g_watchdog_init_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::watchdog_prescaler::div8));
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].reload_value, 100);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[1].prescaler,
              static_cast<std::uint8_t>(hephaestus::hal::watchdog_prescaler::div64));
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[1].reload_value, 500);
}

TEST_F(watchdog_test, zero_reload_value_recorded)
{
    hephaestus::hal::watchdog_config config{};
    config.prescaler = hephaestus::hal::watchdog_prescaler::div4;
    config.reload_value = 0;

    hephaestus::hal::watchdog_init(config);

    ASSERT_EQ(hephaestus::test::g_watchdog_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_watchdog_init_calls[0].reload_value, 0);
}
