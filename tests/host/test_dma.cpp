// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/dma.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class dma_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ---- Init ----

// ── cases ────────────────────────────────────────────────────
TEST_F(dma_test, init_records_controller_and_stream)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma1;
    config.stream = hephaestus::hal::dma_stream::stream3;
    config.channel = hephaestus::hal::dma_channel::channel4;
    config.direction = hephaestus::hal::dma_direction::periph_to_memory;

    hephaestus::hal::dma_init(config);

    ASSERT_EQ(hephaestus::test::g_dma_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].controller,
              static_cast<std::uint8_t>(hephaestus::hal::dma_controller::dma1));
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].stream,
              static_cast<std::uint8_t>(hephaestus::hal::dma_stream::stream3));
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].channel,
              static_cast<std::uint8_t>(hephaestus::hal::dma_channel::channel4));
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].direction,
              static_cast<std::uint8_t>(hephaestus::hal::dma_direction::periph_to_memory));
}

TEST_F(dma_test, init_records_data_sizes)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma2;
    config.stream = hephaestus::hal::dma_stream::stream0;
    config.channel = hephaestus::hal::dma_channel::channel0;
    config.direction = hephaestus::hal::dma_direction::memory_to_periph;
    config.peripheral_size = hephaestus::hal::dma_data_size::half_word;
    config.memory_size = hephaestus::hal::dma_data_size::word;

    hephaestus::hal::dma_init(config);

    ASSERT_EQ(hephaestus::test::g_dma_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].peripheral_size,
              static_cast<std::uint8_t>(hephaestus::hal::dma_data_size::half_word));
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].memory_size,
              static_cast<std::uint8_t>(hephaestus::hal::dma_data_size::word));
}

TEST_F(dma_test, init_records_increment_and_priority)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma1;
    config.stream = hephaestus::hal::dma_stream::stream5;
    config.channel = hephaestus::hal::dma_channel::channel2;
    config.direction = hephaestus::hal::dma_direction::periph_to_memory;
    config.peripheral_increment = true;
    config.memory_increment = false;
    config.priority = hephaestus::hal::dma_priority::very_high;
    config.circular = true;

    hephaestus::hal::dma_init(config);

    ASSERT_EQ(hephaestus::test::g_dma_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_dma_init_calls[0].peripheral_increment);
    EXPECT_FALSE(hephaestus::test::g_dma_init_calls[0].memory_increment);
    EXPECT_EQ(hephaestus::test::g_dma_init_calls[0].priority,
              static_cast<std::uint8_t>(hephaestus::hal::dma_priority::very_high));
    EXPECT_TRUE(hephaestus::test::g_dma_init_calls[0].circular);
    EXPECT_FALSE(hephaestus::test::g_dma_init_calls[0].peripheral_flow);
}

TEST_F(dma_test, init_records_peripheral_flow)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma2;
    config.stream = hephaestus::hal::dma_stream::stream6;
    config.channel = hephaestus::hal::dma_channel::channel4;
    config.direction = hephaestus::hal::dma_direction::periph_to_memory;
    config.peripheral_flow = true;

    hephaestus::hal::dma_init(config);

    ASSERT_EQ(hephaestus::test::g_dma_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_dma_init_calls[0].peripheral_flow);
}

TEST_F(dma_test, init_records_half_transfer_interrupt)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma2;
    config.stream = hephaestus::hal::dma_stream::stream0;
    config.channel = hephaestus::hal::dma_channel::channel0;
    config.direction = hephaestus::hal::dma_direction::periph_to_memory;
    config.circular = true;
    config.half_transfer_interrupt = true;

    hephaestus::hal::dma_init(config);

    ASSERT_EQ(hephaestus::test::g_dma_init_calls.size(), 1u);
    EXPECT_TRUE(hephaestus::test::g_dma_init_calls[0].half_transfer_interrupt);
    EXPECT_EQ(hephaestus::hal::k_dma_flag_half, 0x04u);
}

// ---- Start ----

static void dummy_dma_cb(void*, std::uint8_t) {}

TEST_F(dma_test, start_records_addresses_and_count)
{
    int ctx = 99;

    hephaestus::hal::dma_start(hephaestus::hal::dma_controller::dma1,
                               hephaestus::hal::dma_stream::stream2, 0x40013C0C, 0x20001000, 256,
                               dummy_dma_cb, &ctx);

    ASSERT_EQ(hephaestus::test::g_dma_start_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].controller,
              static_cast<std::uint8_t>(hephaestus::hal::dma_controller::dma1));
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].stream,
              static_cast<std::uint8_t>(hephaestus::hal::dma_stream::stream2));
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].peripheral_addr, 0x40013C0Cu);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].memory_addr, 0x20001000u);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].count, 256u);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].callback,
              reinterpret_cast<void*>(dummy_dma_cb));
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].arg, &ctx);
}

TEST_F(dma_test, start_with_null_callback)
{
    hephaestus::hal::dma_start(hephaestus::hal::dma_controller::dma2,
                               hephaestus::hal::dma_stream::stream7, 0x40004400, 0x20002000, 64,
                               nullptr, nullptr);

    ASSERT_EQ(hephaestus::test::g_dma_start_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].callback, nullptr);
    EXPECT_EQ(hephaestus::test::g_dma_start_calls[0].arg, nullptr);
}

// ---- Stop ----

TEST_F(dma_test, stop_increments_count)
{
    hephaestus::hal::dma_stop(hephaestus::hal::dma_controller::dma1,
                              hephaestus::hal::dma_stream::stream0);
    hephaestus::hal::dma_stop(hephaestus::hal::dma_controller::dma2,
                              hephaestus::hal::dma_stream::stream1);

    EXPECT_EQ(hephaestus::test::g_dma_stop_count, 2u);
}

// ---- IsBusy ----

TEST_F(dma_test, is_busy_returns_false_by_default)
{
    EXPECT_FALSE(hephaestus::hal::dma_is_busy(hephaestus::hal::dma_controller::dma1,
                                              hephaestus::hal::dma_stream::stream0));
}

TEST_F(dma_test, is_busy_returns_injectable_value)
{
    hephaestus::test::g_dma_busy = true;
    EXPECT_TRUE(hephaestus::hal::dma_is_busy(hephaestus::hal::dma_controller::dma1,
                                             hephaestus::hal::dma_stream::stream0));
}

TEST_F(dma_test, busy_status_mapping_uses_global_codes)
{
    EXPECT_EQ(hephaestus::hal::dma_busy_to_status(false), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::dma_busy_to_status(true), ::hephaestus::hal::error::k_busy);
}

// ---- Remaining ----

TEST_F(dma_test, remaining_returns_zero_by_default)
{
    EXPECT_EQ(hephaestus::hal::dma_remaining(hephaestus::hal::dma_controller::dma1,
                                             hephaestus::hal::dma_stream::stream0),
              0u);
}

TEST_F(dma_test, remaining_returns_injectable_value)
{
    hephaestus::test::g_dma_remaining = 42;
    EXPECT_EQ(hephaestus::hal::dma_remaining(hephaestus::hal::dma_controller::dma1,
                                             hephaestus::hal::dma_stream::stream0),
              42u);
}

// ---- Interrupts ----

TEST_F(dma_test, interrupt_enable_increments_count)
{
    hephaestus::hal::dma_interrupt_enable(hephaestus::hal::dma_controller::dma1,
                                          hephaestus::hal::dma_stream::stream0);
    hephaestus::hal::dma_interrupt_enable(hephaestus::hal::dma_controller::dma2,
                                          hephaestus::hal::dma_stream::stream3);

    EXPECT_EQ(hephaestus::test::g_dma_interrupt_enable_count, 2u);
}

TEST_F(dma_test, interrupt_disable_increments_count)
{
    hephaestus::hal::dma_interrupt_disable(hephaestus::hal::dma_controller::dma1,
                                           hephaestus::hal::dma_stream::stream0);

    EXPECT_EQ(hephaestus::test::g_dma_interrupt_disable_count, 1u);
}

TEST_F(dma_test, clear_flags_records_controller_and_stream)
{
    hephaestus::hal::dma_clear_flags(hephaestus::hal::dma_controller::dma2, 6);

    ASSERT_EQ(hephaestus::test::g_dma_clear_flags_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_dma_clear_flags_calls[0].controller,
              static_cast<std::uint8_t>(hephaestus::hal::dma_controller::dma2));
    EXPECT_EQ(hephaestus::test::g_dma_clear_flags_calls[0].stream, 6);
}

// ---- Mock state reset ----

TEST_F(dma_test, mock_state_resets_cleanly)
{
    hephaestus::hal::dma_config config{};
    config.controller = hephaestus::hal::dma_controller::dma1;
    config.stream = hephaestus::hal::dma_stream::stream0;
    config.channel = hephaestus::hal::dma_channel::channel0;
    config.direction = hephaestus::hal::dma_direction::periph_to_memory;
    hephaestus::hal::dma_init(config);
    hephaestus::hal::dma_stop(hephaestus::hal::dma_controller::dma1,
                              hephaestus::hal::dma_stream::stream0);
    hephaestus::test::g_dma_busy = true;
    hephaestus::test::g_dma_remaining = 100;

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_dma_init_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_dma_start_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_dma_clear_flags_calls.empty());
    EXPECT_EQ(hephaestus::test::g_dma_stop_count, 0u);
    EXPECT_FALSE(hephaestus::test::g_dma_busy);
    EXPECT_EQ(hephaestus::test::g_dma_remaining, 0u);
}
