// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class usb_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(usb_test, init_records_config)
{
    hephaestus::hal::usb_device_config config{};
    config.rx_fifo_words = 128;
    config.ep0_tx_fifo_words = 64;
    config.sof_interrupt = true;

    std::int32_t status = hephaestus::hal::usb_device_init(config);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_init_calls[0].rx_fifo_words, 128u);
    EXPECT_EQ(hephaestus::test::g_usb_init_calls[0].ep0_tx_fifo_words, 64u);
    EXPECT_TRUE(hephaestus::test::g_usb_init_calls[0].sof_interrupt);
    EXPECT_TRUE(hephaestus::test::g_usb_init_calls[0].vbus_sensing);
}

TEST_F(usb_test, init_records_disabled_vbus_sensing)
{
    hephaestus::hal::usb_device_config config{};
    config.vbus_sensing = false;

    std::int32_t status = hephaestus::hal::usb_device_init(config);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_init_calls.size(), 1u);
    EXPECT_FALSE(hephaestus::test::g_usb_init_calls[0].vbus_sensing);
}

TEST_F(usb_test, init_rejects_fifo_layout_without_bulk_space)
{
    hephaestus::hal::usb_device_config config{};
    config.rx_fifo_words = 192;
    config.ep0_tx_fifo_words = 64;

    std::int32_t status = hephaestus::hal::usb_device_init(config);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_FALSE(hephaestus::test::g_usb_initialized);
}

TEST_F(usb_test, init_propagates_injected_error)
{
    hephaestus::test::g_usb_init_status = ::hephaestus::hal::error::k_invalid;

    hephaestus::hal::usb_device_config config{};
    std::int32_t status = hephaestus::hal::usb_device_init(config);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_test, start_rejects_without_init)
{
    std::int32_t status = hephaestus::hal::usb_device_start();

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(hephaestus::test::g_usb_start_count, 0u);
}

TEST_F(usb_test, start_succeeds_after_init)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);

    std::int32_t status = hephaestus::hal::usb_device_start();

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::test::g_usb_start_count, 1u);
    EXPECT_TRUE(hephaestus::test::g_usb_started);
}

TEST_F(usb_test, start_propagates_injected_error)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);

    hephaestus::test::g_usb_start_status = ::hephaestus::hal::error::k_busy;

    std::int32_t status = hephaestus::hal::usb_device_start();

    EXPECT_EQ(status, ::hephaestus::hal::error::k_busy);
    EXPECT_EQ(hephaestus::test::g_usb_start_count, 1u);
    EXPECT_FALSE(hephaestus::test::g_usb_started);
}

TEST_F(usb_test, stop_ignored_without_init)
{
    hephaestus::hal::usb_device_stop();

    EXPECT_EQ(hephaestus::test::g_usb_stop_count, 0u);
}

TEST_F(usb_test, stop_counts_after_init)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_device_start(), ::hephaestus::hal::error::k_ok);

    hephaestus::hal::usb_device_stop();
    hephaestus::hal::usb_device_stop();

    EXPECT_EQ(hephaestus::test::g_usb_stop_count, 2u);
    EXPECT_FALSE(hephaestus::test::g_usb_started);
}

TEST_F(usb_test, start_rejects_after_failed_init)
{
    hephaestus::test::g_usb_init_status = ::hephaestus::hal::error::k_invalid;

    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_invalid);

    std::int32_t status = hephaestus::hal::usb_device_start();

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(hephaestus::test::g_usb_start_count, 0u);
}

TEST_F(usb_test, poll_rejects_null_event_pointer)
{
    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(nullptr), ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_test, poll_rejects_before_start_and_does_not_consume_event)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_events = {
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::reset)};

    hephaestus::hal::usb_device_event event = hephaestus::hal::usb_device_event::sof;
    std::int32_t status = hephaestus::hal::usb_device_poll_event(&event);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::none);
    EXPECT_EQ(hephaestus::test::g_usb_event_read_pos, 0u);
}

TEST_F(usb_test, poll_returns_no_data_when_queue_empty)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_device_start(), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_device_event event = hephaestus::hal::usb_device_event::sof;

    std::int32_t status = hephaestus::hal::usb_device_poll_event(&event);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_no_data);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::none);
}

TEST_F(usb_test, poll_consumes_events_in_order)
{
    hephaestus::test::g_usb_events = {
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::reset),
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::enumerated),
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::suspend),
    };
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_device_start(), ::hephaestus::hal::error::k_ok);

    hephaestus::hal::usb_device_event event = hephaestus::hal::usb_device_event::none;

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::reset);

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::enumerated);

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::suspend);

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_no_data);
    EXPECT_EQ(event, hephaestus::hal::usb_device_event::none);
}

TEST_F(usb_test, enumerated_state_tracks_reset_and_enumerated_events)
{
    EXPECT_FALSE(hephaestus::hal::usb_device_enumerated());

    hephaestus::test::g_usb_events = {
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::enumerated),
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::reset),
    };
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_device_start(), ::hephaestus::hal::error::k_ok);

    hephaestus::hal::usb_device_event event = hephaestus::hal::usb_device_event::none;

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_ok);
    EXPECT_TRUE(hephaestus::hal::usb_device_enumerated());

    EXPECT_EQ(hephaestus::hal::usb_device_poll_event(&event), ::hephaestus::hal::error::k_ok);
    EXPECT_FALSE(hephaestus::hal::usb_device_enumerated());
}

TEST_F(usb_test, plug_must_be_a_peripheral_before_connecting)
{
    // ID grounded, no VBUS: the OTG host adapter.
    EXPECT_FALSE(hephaestus::hal::usb_device_plug_is_peripheral(0x00202020u));
    // ID open, no VBUS.
    EXPECT_FALSE(hephaestus::hal::usb_device_plug_is_peripheral(1u << 8));
    // VBUS present, ID grounded.
    EXPECT_FALSE(hephaestus::hal::usb_device_plug_is_peripheral(1u << 11));
    // ID open and VBUS present.
    EXPECT_TRUE(hephaestus::hal::usb_device_plug_is_peripheral((1u << 8) | (1u << 11)));
}

TEST_F(usb_test, reset_clears_usb_mock_state)
{
    hephaestus::hal::usb_device_config config{};
    EXPECT_EQ(hephaestus::hal::usb_device_init(config), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::usb_device_start(), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_device_stop();
    hephaestus::test::g_usb_enumerated = true;
    hephaestus::test::g_usb_events = {
        static_cast<std::uint8_t>(hephaestus::hal::usb_device_event::sof)};
    hephaestus::test::g_usb_event_read_pos = 1;

    hephaestus::test::reset_mock_state();

    EXPECT_TRUE(hephaestus::test::g_usb_init_calls.empty());
    EXPECT_EQ(hephaestus::test::g_usb_start_count, 0u);
    EXPECT_EQ(hephaestus::test::g_usb_stop_count, 0u);
    EXPECT_FALSE(hephaestus::test::g_usb_enumerated);
    EXPECT_FALSE(hephaestus::test::g_usb_initialized);
    EXPECT_FALSE(hephaestus::test::g_usb_started);
    EXPECT_TRUE(hephaestus::test::g_usb_events.empty());
    EXPECT_EQ(hephaestus::test::g_usb_event_read_pos, 0u);
}
