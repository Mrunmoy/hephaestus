// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

#include <vector>

// ── fixture ──────────────────────────────────────────────────
class usb_bulk_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(usb_bulk_test, init_returns_ok_for_valid_ep)
{
    std::int32_t status = hephaestus::hal::usb_bulk_init(1);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_bulk_init_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_init_calls[0].ep_num, 1u);
}

TEST_F(usb_bulk_test, init_rejects_ep0)
{
    std::int32_t status = hephaestus::hal::usb_bulk_init(0);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_bulk_test, init_rejects_out_of_range_ep)
{
    std::int32_t status = hephaestus::hal::usb_bulk_init(2);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_bulk_test, send_succeeds_after_init)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::uint8_t data[64] = {};
    data[0] = 0xAA;
    data[63] = 0xBB;

    std::int32_t status = hephaestus::hal::usb_bulk_send(1, data, 64);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(hephaestus::test::g_usb_bulk_send_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_send_calls[0].ep_num, 1u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_send_calls[0].length, 64u);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_send_calls[0].data[0], 0xAA);
    EXPECT_EQ(hephaestus::test::g_usb_bulk_send_calls[0].data[63], 0xBB);
}

TEST_F(usb_bulk_test, send_rejects_without_init)
{
    std::uint8_t data[8] = {};

    std::int32_t status = hephaestus::hal::usb_bulk_send(1, data, 8);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_bulk_test, send_rejects_larger_than_max_packet)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::uint8_t data[65] = {};
    std::int32_t status = hephaestus::hal::usb_bulk_send(1, data, sizeof(data));

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_usb_bulk_send_calls.empty());
}

TEST_F(usb_bulk_test, send_rejects_null_data_for_non_zero_length)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::int32_t status = hephaestus::hal::usb_bulk_send(1, nullptr, 1);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_TRUE(hephaestus::test::g_usb_bulk_send_calls.empty());
}

TEST_F(usb_bulk_test, send_propagates_injected_busy)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_bulk_send_status = ::hephaestus::hal::error::k_busy;

    std::uint8_t data[8] = {};
    std::int32_t status = hephaestus::hal::usb_bulk_send(1, data, 8);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_busy);
}

TEST_F(usb_bulk_test, receive_returns_no_data_when_empty)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::uint8_t buf[64] = {};
    std::uint16_t out_len = 0;

    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, buf, 64, &out_len);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_no_data);
    EXPECT_EQ(out_len, 0u);
}

TEST_F(usb_bulk_test, receive_returns_pending_data)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    // Inject a received packet
    hephaestus::test::g_usb_bulk_rx_packets.push_back({0x01, 0x02, 0x03});

    std::uint8_t buf[64] = {};
    std::uint16_t out_len = 0;

    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, buf, 64, &out_len);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(out_len, 3u);
    EXPECT_EQ(buf[0], 0x01);
    EXPECT_EQ(buf[1], 0x02);
    EXPECT_EQ(buf[2], 0x03);
}

TEST_F(usb_bulk_test, receive_rejects_buffer_too_small)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::vector<std::uint8_t> big_packet(64, 0xCC);
    hephaestus::test::g_usb_bulk_rx_packets.push_back(big_packet);

    std::uint8_t buf[8] = {};
    std::uint16_t out_len = 0;

    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, buf, 8, &out_len);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_no_mem);
    EXPECT_EQ(out_len, 0u);
}

TEST_F(usb_bulk_test, receive_rejects_larger_than_max_packet)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::vector<std::uint8_t> big_packet(65, 0xCC);
    hephaestus::test::g_usb_bulk_rx_packets.push_back(big_packet);

    std::uint8_t buf[64] = {};
    std::uint16_t out_len = 123;

    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, buf, sizeof(buf), &out_len);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(out_len, 0u);
}

TEST_F(usb_bulk_test, tx_ready_true_by_default)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    EXPECT_TRUE(hephaestus::hal::usb_bulk_tx_ready(1));
}

TEST_F(usb_bulk_test, tx_ready_false_when_injected)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);
    hephaestus::test::g_usb_bulk_tx_ready = false;

    EXPECT_FALSE(hephaestus::hal::usb_bulk_tx_ready(1));
}

TEST_F(usb_bulk_test, tx_ready_false_without_init)
{
    EXPECT_FALSE(hephaestus::hal::usb_bulk_tx_ready(1));
}

TEST_F(usb_bulk_test, set_halt_false_clears_cached_halt)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);
    hephaestus::hal::usb_bulk_set_halt(1, true, true);

    hephaestus::hal::usb_bulk_set_halt(1, true, false);

    EXPECT_FALSE(hephaestus::hal::usb_bulk_is_halted(1, true));
}

TEST_F(usb_bulk_test, receive_rejects_null_buffer)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::uint16_t out_len = 0;
    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, nullptr, 64, &out_len);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}

TEST_F(usb_bulk_test, receive_rejects_null_out_len)
{
    EXPECT_EQ(hephaestus::hal::usb_bulk_init(1), ::hephaestus::hal::error::k_ok);

    std::uint8_t buf[64] = {};
    std::int32_t status = hephaestus::hal::usb_bulk_receive(1, buf, 64, nullptr);

    EXPECT_EQ(status, ::hephaestus::hal::error::k_invalid);
}
