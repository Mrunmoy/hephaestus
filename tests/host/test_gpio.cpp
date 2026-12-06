// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gpio.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class gpio_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(gpio_test, init_records_port_and_pin)
{
    hephaestus::hal::gpio_config config{};
    config.port = hephaestus::hal::gpio_port::D;
    config.pin = 12;
    config.mode = hephaestus::hal::pin_mode::output;
    config.speed = hephaestus::hal::output_speed::low;
    config.output_type = hephaestus::hal::gpio_output_type::push_pull;

    hephaestus::hal::gpio_init(config);

    ASSERT_EQ(hephaestus::test::g_gpio_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_init_calls[0].port,
              static_cast<std::uint8_t>(hephaestus::hal::gpio_port::D));
    EXPECT_EQ(hephaestus::test::g_gpio_init_calls[0].pin, 12);
    EXPECT_EQ(hephaestus::test::g_gpio_init_calls[0].mode,
              static_cast<std::uint8_t>(hephaestus::hal::pin_mode::output));
}

TEST_F(gpio_test, init_records_alternate_function)
{
    hephaestus::hal::gpio_config config{};
    config.port = hephaestus::hal::gpio_port::A;
    config.pin = 2;
    config.mode = hephaestus::hal::pin_mode::alternate_function;
    config.alternate_function = 7;

    hephaestus::hal::gpio_init(config);

    ASSERT_EQ(hephaestus::test::g_gpio_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_init_calls[0].mode,
              static_cast<std::uint8_t>(hephaestus::hal::pin_mode::alternate_function));
    EXPECT_EQ(hephaestus::test::g_gpio_init_calls[0].alternate_function, 7);
}

TEST_F(gpio_test, set_records_action)
{
    hephaestus::hal::gpio_set(hephaestus::hal::gpio_port::D, 12);

    ASSERT_EQ(hephaestus::test::g_gpio_pin_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].type,
              hephaestus::test::gpio_pin_action::type::set);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].port,
              static_cast<std::uint8_t>(hephaestus::hal::gpio_port::D));
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].pin, 12);
}

TEST_F(gpio_test, clear_records_action)
{
    hephaestus::hal::gpio_clear(hephaestus::hal::gpio_port::B, 5);

    ASSERT_EQ(hephaestus::test::g_gpio_pin_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].type,
              hephaestus::test::gpio_pin_action::type::clear);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].port,
              static_cast<std::uint8_t>(hephaestus::hal::gpio_port::B));
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].pin, 5);
}

TEST_F(gpio_test, toggle_records_action)
{
    hephaestus::hal::gpio_toggle(hephaestus::hal::gpio_port::C, 3);

    ASSERT_EQ(hephaestus::test::g_gpio_pin_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].type,
              hephaestus::test::gpio_pin_action::type::toggle);
}

TEST_F(gpio_test, reset_records_distinct_action)
{
    hephaestus::hal::gpio_reset_pin(hephaestus::hal::gpio_port::A, 7);

    ASSERT_EQ(hephaestus::test::g_gpio_pin_actions.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].type,
              hephaestus::test::gpio_pin_action::type::reset);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].port,
              static_cast<std::uint8_t>(hephaestus::hal::gpio_port::A));
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].pin, 7);
}

TEST_F(gpio_test, read_returns_configured_value)
{
    hephaestus::test::g_gpio_read_value = true;
    EXPECT_TRUE(hephaestus::hal::gpio_read(hephaestus::hal::gpio_port::A, 0));

    hephaestus::test::g_gpio_read_value = false;
    EXPECT_FALSE(hephaestus::hal::gpio_read(hephaestus::hal::gpio_port::A, 0));
}

TEST_F(gpio_test, multiple_actions_record_in_order)
{
    hephaestus::hal::gpio_set(hephaestus::hal::gpio_port::D, 12);
    hephaestus::hal::gpio_clear(hephaestus::hal::gpio_port::D, 12);
    hephaestus::hal::gpio_toggle(hephaestus::hal::gpio_port::D, 12);

    ASSERT_EQ(hephaestus::test::g_gpio_pin_actions.size(), 3u);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[0].type,
              hephaestus::test::gpio_pin_action::type::set);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[1].type,
              hephaestus::test::gpio_pin_action::type::clear);
    EXPECT_EQ(hephaestus::test::g_gpio_pin_actions[2].type,
              hephaestus::test::gpio_pin_action::type::toggle);
}
