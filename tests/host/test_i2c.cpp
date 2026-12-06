// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/i2c.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class i2c_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(i2c_test, error_mapping_uses_global_status_codes)
{
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::ok),
              ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::nack),
              ::hephaestus::hal::error::k_no_ack);
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::bus_error),
              ::hephaestus::hal::error::k_io);
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::arbitration_lost),
              ::hephaestus::hal::error::k_busy);
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::timeout),
              ::hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(hephaestus::hal::i2c_error_to_status(hephaestus::hal::i2c_error::invalid),
              ::hephaestus::hal::error::k_invalid);
}

// ---- Init ----

TEST_F(i2c_test, init_records_id_and_speed)
{
    hephaestus::hal::i2c_config config{};
    config.id = hephaestus::hal::i2c_id::i2c1;
    config.speed = hephaestus::hal::i2c_speed::standard;

    hephaestus::hal::i2c_init(config);

    ASSERT_EQ(hephaestus::test::g_i2c_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
    EXPECT_EQ(hephaestus::test::g_i2c_init_calls[0].speed,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_speed::standard));
}

TEST_F(i2c_test, init_records_fast_mode)
{
    hephaestus::hal::i2c_config config{};
    config.id = hephaestus::hal::i2c_id::i2c2;
    config.speed = hephaestus::hal::i2c_speed::fast;

    hephaestus::hal::i2c_init(config);

    ASSERT_EQ(hephaestus::test::g_i2c_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_init_calls[0].speed,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_speed::fast));
}

TEST_F(i2c_test, init_records_filter_settings)
{
    hephaestus::hal::i2c_config config{};
    config.id = hephaestus::hal::i2c_id::i2c3;
    config.analog_filter = false;
    config.digital_filter_coeff = 5;

    hephaestus::hal::i2c_init(config);

    ASSERT_EQ(hephaestus::test::g_i2c_init_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_i2c_init_calls[0].analog_filter);
    EXPECT_EQ(hephaestus::test::g_i2c_init_calls[0].digital_filter_coeff, 5u);
}

// ---- Write ----

TEST_F(i2c_test, write_records_id_addr_and_length)
{
    std::uint8_t data[] = {0x10, 0x20};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write(hephaestus::hal::i2c_id::i2c1, 0x50, data, 2);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::ok);
    ASSERT_EQ(hephaestus::test::g_i2c_write_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_write_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
    EXPECT_EQ(hephaestus::test::g_i2c_write_calls[0].addr, 0x50);
    EXPECT_EQ(hephaestus::test::g_i2c_write_calls[0].length, 2u);
}

TEST_F(i2c_test, write_returns_injectable_error)
{
    hephaestus::test::g_i2c_return_error =
        static_cast<std::uint8_t>(hephaestus::hal::i2c_error::nack);

    std::uint8_t data[] = {0x01};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write(hephaestus::hal::i2c_id::i2c1, 0x68, data, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::nack);
}

TEST_F(i2c_test, write_single_byte)
{
    std::uint8_t data[] = {0xFF};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write(hephaestus::hal::i2c_id::i2c2, 0x3C, data, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::ok);
    ASSERT_EQ(hephaestus::test::g_i2c_write_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_write_calls[0].length, 1u);
}

TEST_F(i2c_test, write_invalid_id_returns_invalid)
{
    std::uint8_t data[] = {0x12};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write(static_cast<hephaestus::hal::i2c_id>(99), 0x50, data, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_calls.empty());
}

TEST_F(i2c_test, write_null_data_with_length_returns_invalid)
{
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write(hephaestus::hal::i2c_id::i2c1, 0x50, nullptr, 1);
    EXPECT_EQ(err, hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_calls.empty());
}

// ---- Read ----

TEST_F(i2c_test, read_records_id_addr_and_length)
{
    std::uint8_t buf[3] = {};
    hephaestus::test::g_i2c_rx_data = {0xAA, 0xBB, 0xCC};

    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_read(hephaestus::hal::i2c_id::i2c1, 0x50, buf, 3);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::ok);
    ASSERT_EQ(hephaestus::test::g_i2c_read_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_read_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
    EXPECT_EQ(hephaestus::test::g_i2c_read_calls[0].addr, 0x50);
    EXPECT_EQ(hephaestus::test::g_i2c_read_calls[0].length, 3u);
}

TEST_F(i2c_test, read_fills_buffer_from_injectable_data)
{
    std::uint8_t buf[2] = {};
    hephaestus::test::g_i2c_rx_data = {0xDE, 0xAD};

    EXPECT_EQ(hephaestus::hal::i2c_read(hephaestus::hal::i2c_id::i2c1, 0x50, buf, 2),
              hephaestus::hal::i2c_error::ok);

    EXPECT_EQ(buf[0], 0xDE);
    EXPECT_EQ(buf[1], 0xAD);
}

TEST_F(i2c_test, read_returns_injectable_error)
{
    hephaestus::test::g_i2c_return_error =
        static_cast<std::uint8_t>(hephaestus::hal::i2c_error::bus_error);

    std::uint8_t buf[1] = {};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_read(hephaestus::hal::i2c_id::i2c1, 0x50, buf, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::bus_error);
}

TEST_F(i2c_test, read_single_byte)
{
    std::uint8_t buf[1] = {};
    hephaestus::test::g_i2c_rx_data = {0x42};

    EXPECT_EQ(hephaestus::hal::i2c_read(hephaestus::hal::i2c_id::i2c1, 0x68, buf, 1),
              hephaestus::hal::i2c_error::ok);

    EXPECT_EQ(buf[0], 0x42);
}

TEST_F(i2c_test, read_invalid_id_returns_invalid)
{
    std::uint8_t buf[1] = {};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_read(static_cast<hephaestus::hal::i2c_id>(99), 0x50, buf, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_read_calls.empty());
}

TEST_F(i2c_test, read_null_buffer_with_length_returns_invalid)
{
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_read(hephaestus::hal::i2c_id::i2c1, 0x50, nullptr, 1);
    EXPECT_EQ(err, hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_read_calls.empty());
}

// ---- write_read ----

TEST_F(i2c_test, write_read_records_both_lengths)
{
    std::uint8_t tx[] = {0x00};
    std::uint8_t rx[2] = {};
    hephaestus::test::g_i2c_rx_data = {0x11, 0x22};

    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write_read(hephaestus::hal::i2c_id::i2c1, 0x50, tx, 1, rx, 2);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::ok);
    ASSERT_EQ(hephaestus::test::g_i2c_write_read_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_write_read_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
    EXPECT_EQ(hephaestus::test::g_i2c_write_read_calls[0].addr, 0x50);
    EXPECT_EQ(hephaestus::test::g_i2c_write_read_calls[0].tx_length, 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_write_read_calls[0].rx_length, 2u);
}

TEST_F(i2c_test, write_read_fills_rx_buffer)
{
    std::uint8_t tx[] = {0x0D};
    std::uint8_t rx[3] = {};
    hephaestus::test::g_i2c_rx_data = {0xA0, 0xB0, 0xC0};

    EXPECT_EQ(hephaestus::hal::i2c_write_read(hephaestus::hal::i2c_id::i2c1, 0x68, tx, 1, rx, 3),
              hephaestus::hal::i2c_error::ok);

    EXPECT_EQ(rx[0], 0xA0);
    EXPECT_EQ(rx[1], 0xB0);
    EXPECT_EQ(rx[2], 0xC0);
}

TEST_F(i2c_test, write_read_invalid_id_returns_invalid)
{
    std::uint8_t tx[] = {0x00};
    std::uint8_t rx[1] = {};
    hephaestus::hal::i2c_error err = hephaestus::hal::i2c_write_read(
        static_cast<hephaestus::hal::i2c_id>(99), 0x50, tx, 1, rx, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_read_calls.empty());
}

TEST_F(i2c_test, write_read_returns_injectable_error)
{
    hephaestus::test::g_i2c_return_error =
        static_cast<std::uint8_t>(hephaestus::hal::i2c_error::arbitration_lost);

    std::uint8_t tx[] = {0x00};
    std::uint8_t rx[1] = {};
    hephaestus::hal::i2c_error err =
        hephaestus::hal::i2c_write_read(hephaestus::hal::i2c_id::i2c1, 0x50, tx, 1, rx, 1);

    EXPECT_EQ(err, hephaestus::hal::i2c_error::arbitration_lost);
}

TEST_F(i2c_test, write_read_null_pointers_return_invalid)
{
    std::uint8_t rx[1] = {};
    std::uint8_t tx[1] = {0x00};

    EXPECT_EQ(
        hephaestus::hal::i2c_write_read(hephaestus::hal::i2c_id::i2c1, 0x50, nullptr, 1, rx, 1),
        hephaestus::hal::i2c_error::invalid);
    EXPECT_EQ(
        hephaestus::hal::i2c_write_read(hephaestus::hal::i2c_id::i2c1, 0x50, tx, 1, nullptr, 1),
        hephaestus::hal::i2c_error::invalid);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_read_calls.empty());
}

// ---- Async write ----

TEST_F(i2c_test, async_write_records_call)
{
    auto cb = [](void*, hephaestus::hal::i2c_error) {};
    std::uint8_t data[] = {0x01, 0x02};

    hephaestus::hal::i2c_write_async(hephaestus::hal::i2c_id::i2c1, 0x50, data, 2, cb, nullptr);

    EXPECT_EQ(hephaestus::test::g_i2c_async_write_count, 1u);
    ASSERT_EQ(hephaestus::test::g_i2c_write_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_write_calls[0].length, 2u);
}

TEST_F(i2c_test, async_write_invokes_callback)
{
    bool called = false;
    auto cb = [](void* arg, hephaestus::hal::i2c_error) { *static_cast<bool*>(arg) = true; };

    std::uint8_t data[] = {0x00};
    hephaestus::hal::i2c_write_async(hephaestus::hal::i2c_id::i2c1, 0x50, data, 1, cb, &called);

    EXPECT_TRUE(called);
}

TEST_F(i2c_test, async_write_zero_length_does_nothing)
{
    bool called = false;
    auto cb = [](void* arg, hephaestus::hal::i2c_error) { *static_cast<bool*>(arg) = true; };

    std::uint8_t data[] = {0xAA};
    hephaestus::hal::i2c_write_async(hephaestus::hal::i2c_id::i2c1, 0x50, data, 0, cb, &called);

    EXPECT_FALSE(called);
    EXPECT_EQ(hephaestus::test::g_i2c_async_write_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_calls.empty());
}

TEST_F(i2c_test, async_write_invalid_id_invokes_invalid_callback)
{
    struct callback_state
    {
        bool called = false;
        hephaestus::hal::i2c_error error = hephaestus::hal::i2c_error::ok;
    };

    auto cb = [](void* arg, hephaestus::hal::i2c_error err)
    {
        callback_state* state = static_cast<callback_state*>(arg);
        state->called = true;
        state->error = err;
    };

    callback_state state;
    std::uint8_t data[] = {0xAA};
    hephaestus::hal::i2c_write_async(static_cast<hephaestus::hal::i2c_id>(99), 0x50, data, 1, cb,
                                     &state);

    EXPECT_TRUE(state.called);
    EXPECT_EQ(state.error, hephaestus::hal::i2c_error::invalid);
    EXPECT_EQ(hephaestus::test::g_i2c_async_write_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_i2c_write_calls.empty());
}

// ---- Async read ----

TEST_F(i2c_test, async_read_records_call)
{
    auto cb = [](void*, hephaestus::hal::i2c_error) {};
    std::uint8_t buf[4] = {};

    hephaestus::hal::i2c_read_async(hephaestus::hal::i2c_id::i2c2, 0x68, buf, 4, cb, nullptr);

    EXPECT_EQ(hephaestus::test::g_i2c_async_read_count, 1u);
    ASSERT_EQ(hephaestus::test::g_i2c_read_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_read_calls[0].length, 4u);
}

TEST_F(i2c_test, async_read_fills_buffer)
{
    std::uint8_t buf[2] = {};
    hephaestus::test::g_i2c_rx_data = {0xCA, 0xFE};

    hephaestus::hal::i2c_read_async(hephaestus::hal::i2c_id::i2c1, 0x50, buf, 2, nullptr, nullptr);

    EXPECT_EQ(buf[0], 0xCA);
    EXPECT_EQ(buf[1], 0xFE);
}

TEST_F(i2c_test, async_read_zero_length_does_nothing)
{
    bool called = false;
    auto cb = [](void* arg, hephaestus::hal::i2c_error) { *static_cast<bool*>(arg) = true; };

    std::uint8_t buf[2] = {};
    hephaestus::hal::i2c_read_async(hephaestus::hal::i2c_id::i2c1, 0x50, buf, 0, cb, &called);

    EXPECT_FALSE(called);
    EXPECT_EQ(hephaestus::test::g_i2c_async_read_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_i2c_read_calls.empty());
}

TEST_F(i2c_test, async_read_null_buffer_invokes_invalid_callback)
{
    struct callback_state
    {
        bool called = false;
        hephaestus::hal::i2c_error error = hephaestus::hal::i2c_error::ok;
    };

    auto cb = [](void* arg, hephaestus::hal::i2c_error err)
    {
        callback_state* state = static_cast<callback_state*>(arg);
        state->called = true;
        state->error = err;
    };

    callback_state state;
    hephaestus::hal::i2c_read_async(hephaestus::hal::i2c_id::i2c1, 0x50, nullptr, 1, cb, &state);

    EXPECT_TRUE(state.called);
    EXPECT_EQ(state.error, hephaestus::hal::i2c_error::invalid);
    EXPECT_EQ(hephaestus::test::g_i2c_async_read_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_i2c_read_calls.empty());
}

// ---- Slave init ----

TEST_F(i2c_test, i2c_slave_init_records_own_addr)
{
    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, nullptr);

    ASSERT_EQ(hephaestus::test::g_i2c_slave_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::i2c_id::i2c1));
    EXPECT_EQ(hephaestus::test::g_i2c_slave_init_calls[0].own_addr, 0x44);
}

TEST_F(i2c_test, i2c_slave_init_records_callbacks)
{
    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, nullptr);

    ASSERT_EQ(hephaestus::test::g_i2c_slave_init_calls.size(), 1u);
    EXPECT_NE(hephaestus::test::g_i2c_slave_init_calls[0].rx_callback, nullptr);
    EXPECT_NE(hephaestus::test::g_i2c_slave_init_calls[0].tx_callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_rx_callback,
              hephaestus::test::g_i2c_slave_init_calls[0].rx_callback);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_tx_callback,
              hephaestus::test::g_i2c_slave_init_calls[0].tx_callback);
}

TEST_F(i2c_test, i2c_slave_init_stores_arg)
{
    int dummy = 42;
    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c2, 0x50, rx_cb, tx_cb, &dummy);

    ASSERT_EQ(hephaestus::test::g_i2c_slave_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_init_calls[0].arg, &dummy);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_arg, &dummy);
}

TEST_F(i2c_test, i2c_slave_multiple_inits)
{
    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, nullptr);
    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c2, 0x55, rx_cb, tx_cb, nullptr);

    ASSERT_EQ(hephaestus::test::g_i2c_slave_init_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_init_calls[0].own_addr, 0x44);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_init_calls[1].own_addr, 0x55);
}

// ---- Slave enable/disable ----

TEST_F(i2c_test, i2c_slave_enable_records_call)
{
    hephaestus::hal::i2c_slave_enable(hephaestus::hal::i2c_id::i2c1);

    EXPECT_EQ(hephaestus::test::g_i2c_slave_enable_count, 1u);
    EXPECT_TRUE(hephaestus::test::g_i2c_slave_active);
}

TEST_F(i2c_test, i2c_slave_disable_records_call)
{
    hephaestus::test::g_i2c_slave_active = true;
    hephaestus::hal::i2c_slave_disable(hephaestus::hal::i2c_id::i2c1);

    EXPECT_EQ(hephaestus::test::g_i2c_slave_disable_count, 1u);
    EXPECT_FALSE(hephaestus::test::g_i2c_slave_active);
}

TEST_F(i2c_test, i2c_slave_enable_then_disable_clears_state)
{
    hephaestus::hal::i2c_slave_enable(hephaestus::hal::i2c_id::i2c1);
    EXPECT_TRUE(hephaestus::test::g_i2c_slave_active);

    hephaestus::hal::i2c_slave_disable(hephaestus::hal::i2c_id::i2c1);
    EXPECT_FALSE(hephaestus::test::g_i2c_slave_active);

    EXPECT_EQ(hephaestus::test::g_i2c_slave_enable_count, 1u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_disable_count, 1u);
}

TEST_F(i2c_test, i2c_slave_invalid_id_does_nothing)
{
    hephaestus::hal::i2c_slave_enable(static_cast<hephaestus::hal::i2c_id>(99));
    hephaestus::hal::i2c_slave_disable(static_cast<hephaestus::hal::i2c_id>(99));

    EXPECT_EQ(hephaestus::test::g_i2c_slave_enable_count, 0u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_disable_count, 0u);
    EXPECT_FALSE(hephaestus::test::g_i2c_slave_active);
}

// ---- Slave callback simulation ----

TEST_F(i2c_test, i2c_slave_rx_callback_invoked)
{
    bool called = false;
    std::size_t rx_len = 0;

    auto rx_cb = [](void* arg, const std::uint8_t* /* data */, std::size_t length)
    {
        std::pair<bool*, std::size_t*>* info = static_cast<std::pair<bool*, std::size_t*>*>(arg);
        *info->first = true;
        *info->second = length;
    };
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    std::pair<bool*, std::size_t*> info(&called, &rx_len);
    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, &info);

    // Simulate ISR invoking the stored callback
    hephaestus::hal::i2c_slave_rx_callback_fn fn =
        reinterpret_cast<hephaestus::hal::i2c_slave_rx_callback_fn>(
            hephaestus::test::g_i2c_slave_rx_callback);
    std::uint8_t data[] = {0xAB, 0xCD};
    fn(hephaestus::test::g_i2c_slave_arg, data, 2);

    EXPECT_TRUE(called);
    EXPECT_EQ(rx_len, 2u);
}

TEST_F(i2c_test, i2c_slave_tx_callback_invoked)
{
    bool called = false;

    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void* arg, std::uint8_t* data, std::size_t* length, std::size_t max_length)
    {
        *static_cast<bool*>(arg) = true;
        if (max_length >= 2)
        {
            data[0] = 0xDE;
            data[1] = 0xAD;
            *length = 2;
        }
    };

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, &called);

    // Simulate ISR invoking the stored TX callback
    hephaestus::hal::i2c_slave_tx_callback_fn fn =
        reinterpret_cast<hephaestus::hal::i2c_slave_tx_callback_fn>(
            hephaestus::test::g_i2c_slave_tx_callback);
    std::uint8_t buf[4] = {};
    std::size_t len = 0;
    fn(hephaestus::test::g_i2c_slave_arg, buf, &len, 4);

    EXPECT_TRUE(called);
    EXPECT_EQ(len, 2u);
    EXPECT_EQ(buf[0], 0xDE);
    EXPECT_EQ(buf[1], 0xAD);
}

// ---- Slave mock state reset ----

TEST_F(i2c_test, i2c_slave_state_resets_cleanly)
{
    auto rx_cb = [](void*, const std::uint8_t*, std::size_t) {};
    auto tx_cb = [](void*, std::uint8_t*, std::size_t*, std::size_t) {};

    hephaestus::hal::i2c_slave_init(hephaestus::hal::i2c_id::i2c1, 0x44, rx_cb, tx_cb, nullptr);
    hephaestus::hal::i2c_slave_enable(hephaestus::hal::i2c_id::i2c1);

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_i2c_slave_init_calls.empty());
    EXPECT_EQ(hephaestus::test::g_i2c_slave_enable_count, 0u);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_disable_count, 0u);
    EXPECT_FALSE(hephaestus::test::g_i2c_slave_active);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_rx_callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_tx_callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_i2c_slave_arg, nullptr);
}

// ---- Mock state reset ----

TEST_F(i2c_test, mock_state_resets_cleanly)
{
    hephaestus::hal::i2c_config config{};
    config.id = hephaestus::hal::i2c_id::i2c1;
    hephaestus::hal::i2c_init(config);
    hephaestus::test::g_i2c_return_error = 1;
    hephaestus::test::g_i2c_rx_data = {0x01};
    hephaestus::test::g_i2c_async_write_count = 3;

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_i2c_init_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_i2c_write_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_i2c_read_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_i2c_write_read_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_i2c_rx_data.empty());
    EXPECT_EQ(hephaestus::test::g_i2c_rx_read_pos, 0u);
    EXPECT_EQ(hephaestus::test::g_i2c_return_error, 0u);
    EXPECT_EQ(hephaestus::test::g_i2c_async_write_count, 0u);
    EXPECT_EQ(hephaestus::test::g_i2c_async_read_count, 0u);
}
