// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/uart.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class uart_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- Init ----

// ── cases ────────────────────────────────────────────────────
TEST_F(uart_test, init_records_id_and_baud)
{
    hephaestus::hal::uart_config config{};
    config.id = hephaestus::hal::uart_id::usart1;
    config.baud_rate = 115200;

    hephaestus::hal::uart_init(config);

    ASSERT_EQ(hephaestus::test::g_uart_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_uart_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::uart_id::usart1));
    EXPECT_EQ(hephaestus::test::g_uart_init_calls[0].baud_rate, 115200u);
}

TEST_F(uart_test, init_records_different_baud)
{
    hephaestus::hal::uart_config config{};
    config.id = hephaestus::hal::uart_id::usart2;
    config.baud_rate = 9600;

    hephaestus::hal::uart_init(config);

    ASSERT_EQ(hephaestus::test::g_uart_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_uart_init_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::uart_id::usart2));
    EXPECT_EQ(hephaestus::test::g_uart_init_calls[0].baud_rate, 9600u);
    EXPECT_FALSE(hephaestus::test::g_uart_init_calls[0].local_loopback);
}

TEST_F(uart_test, init_records_local_loopback)
{
    hephaestus::hal::uart_config config{};
    config.id = hephaestus::hal::uart_id::usart2;
    config.baud_rate = 115200;
    config.local_loopback = true;

    hephaestus::hal::uart_init(config);

    ASSERT_EQ(hephaestus::test::g_uart_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_uart_init_calls[0].local_loopback);
}

// ---- PutChar / WriteString ----

TEST_F(uart_test, put_char_records_id_and_char)
{
    hephaestus::hal::uart_put_char(hephaestus::hal::uart_id::usart1, 'A');

    ASSERT_EQ(hephaestus::test::g_uart_put_char_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_uart_put_char_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::uart_id::usart1));
    EXPECT_EQ(hephaestus::test::g_uart_put_char_calls[0].c, 'A');
}

TEST_F(uart_test, write_string_records_all_chars)
{
    hephaestus::hal::uart_write_string(hephaestus::hal::uart_id::usart1, "Hi");

    ASSERT_EQ(hephaestus::test::g_uart_put_char_calls.size(), 2u);
    EXPECT_EQ(hephaestus::test::g_uart_put_char_calls[0].c, 'H');
    EXPECT_EQ(hephaestus::test::g_uart_put_char_calls[1].c, 'i');
}

// ---- TryGetChar ----

TEST_F(uart_test, try_get_char_returns_false_when_empty)
{
    char c = 0;
    EXPECT_FALSE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
}

TEST_F(uart_test, try_get_char_returns_true_with_data)
{
    hephaestus::test::g_uart_rx_buffer = {'X'};
    char c = 0;
    EXPECT_TRUE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
    EXPECT_EQ(c, 'X');
}

TEST_F(uart_test, try_get_char_reads_in_order)
{
    hephaestus::test::g_uart_rx_buffer = {'A', 'B', 'C'};

    char c = 0;
    EXPECT_TRUE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
    EXPECT_EQ(c, 'A');
    EXPECT_TRUE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
    EXPECT_EQ(c, 'B');
    EXPECT_TRUE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
    EXPECT_EQ(c, 'C');
    EXPECT_FALSE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
}

TEST_F(uart_test, try_get_char_status_mapping_uses_global_codes)
{
    EXPECT_EQ(hephaestus::hal::uart_try_get_char_to_status(true), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::uart_try_get_char_to_status(false),
              ::hephaestus::hal::error::k_again);
}

// ---- GetChar ----

TEST_F(uart_test, get_char_returns_buffered_data)
{
    hephaestus::test::g_uart_rx_buffer = {'Z'};
    EXPECT_EQ(hephaestus::hal::uart_get_char(hephaestus::hal::uart_id::usart1), 'Z');
}

// ---- RxInterruptEnable ----

static void dummy_notify(void*) {}

TEST_F(uart_test, rx_interrupt_enable_records_callback_and_arg)
{
    int dummy = 42;
    hephaestus::hal::uart_rx_interrupt_enable(hephaestus::hal::uart_id::usart1, dummy_notify,
                                              &dummy);

    ASSERT_EQ(hephaestus::test::g_uart_rx_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_uart_rx_enable_calls[0].id,
              static_cast<std::uint8_t>(hephaestus::hal::uart_id::usart1));
    EXPECT_EQ(hephaestus::test::g_uart_rx_enable_calls[0].notify_fn,
              reinterpret_cast<void*>(dummy_notify));
    EXPECT_EQ(hephaestus::test::g_uart_rx_enable_calls[0].notify_arg, &dummy);
}

TEST_F(uart_test, rx_interrupt_enable_sets_enabled_flag)
{
    EXPECT_FALSE(hephaestus::test::g_uart_rx_interrupt_enabled);
    hephaestus::hal::uart_rx_interrupt_enable(hephaestus::hal::uart_id::usart1, nullptr, nullptr);
    EXPECT_TRUE(hephaestus::test::g_uart_rx_interrupt_enabled);
}

// ---- RxInterruptDisable ----

TEST_F(uart_test, rx_interrupt_disable_clears_flag)
{
    hephaestus::hal::uart_rx_interrupt_enable(hephaestus::hal::uart_id::usart1, nullptr, nullptr);
    EXPECT_TRUE(hephaestus::test::g_uart_rx_interrupt_enabled);

    hephaestus::hal::uart_rx_interrupt_disable(hephaestus::hal::uart_id::usart1);
    EXPECT_FALSE(hephaestus::test::g_uart_rx_interrupt_enabled);
}

TEST_F(uart_test, rx_interrupt_disable_increments_count)
{
    hephaestus::hal::uart_rx_interrupt_disable(hephaestus::hal::uart_id::usart1);
    hephaestus::hal::uart_rx_interrupt_disable(hephaestus::hal::uart_id::usart2);

    EXPECT_EQ(hephaestus::test::g_uart_rx_interrupt_disable_count, 2u);
}

// ---- RxBufferCount ----

TEST_F(uart_test, rx_buffer_count_returns_zero_when_empty)
{
    EXPECT_EQ(hephaestus::hal::uart_rx_buffer_count(hephaestus::hal::uart_id::usart1), 0u);
}

TEST_F(uart_test, rx_buffer_count_tracks_available_data)
{
    hephaestus::test::g_uart_rx_buffer = {'a', 'b', 'c'};
    EXPECT_EQ(hephaestus::hal::uart_rx_buffer_count(hephaestus::hal::uart_id::usart1), 3u);

    char c;
    EXPECT_TRUE(hephaestus::hal::uart_try_get_char(hephaestus::hal::uart_id::usart1, &c));
    EXPECT_EQ(hephaestus::hal::uart_rx_buffer_count(hephaestus::hal::uart_id::usart1), 2u);
}

// ---- Mock state reset ----

TEST_F(uart_test, mock_state_resets_cleanly)
{
    hephaestus::hal::uart_put_char(hephaestus::hal::uart_id::usart1, 'X');
    hephaestus::hal::uart_rx_interrupt_enable(hephaestus::hal::uart_id::usart1, nullptr, nullptr);
    hephaestus::hal::uart_rx_interrupt_disable(hephaestus::hal::uart_id::usart1);

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_uart_put_char_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_uart_rx_enable_calls.empty());
    EXPECT_FALSE(hephaestus::test::g_uart_rx_interrupt_enabled);
    EXPECT_EQ(hephaestus::test::g_uart_rx_interrupt_disable_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_uart_rx_buffer.empty());
    EXPECT_EQ(hephaestus::test::g_uart_rx_read_pos, 0u);
}
