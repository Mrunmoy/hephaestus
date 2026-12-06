// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sdio.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstring>

// ── fixture ──────────────────────────────────────────────────
class sdio_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// -- Init tests --

// ── cases ────────────────────────────────────────────────────
TEST_F(sdio_test, init_increments_call_count)
{
    EXPECT_EQ(hephaestus::hal::sdio_init(), hephaestus::hal::sdio_error::ok);

    EXPECT_EQ(hephaestus::test::g_sdio_init_count, 1u);
}

TEST_F(sdio_test, init_returns_ok_by_default)
{
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_init();

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
}

TEST_F(sdio_test, init_returns_injected_error)
{
    hephaestus::test::g_sdio_init_return_code =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::no_card);

    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_init();

    EXPECT_EQ(result, hephaestus::hal::sdio_error::no_card);
}

TEST_F(sdio_test, init_returns_timeout)
{
    hephaestus::test::g_sdio_init_return_code =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::timeout);

    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_init();

    EXPECT_EQ(result, hephaestus::hal::sdio_error::timeout);
}

// -- Single-block read tests --

TEST_F(sdio_test, read_block_records_call)
{
    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_read_block(42, buf.data()), hephaestus::hal::sdio_error::ok);

    ASSERT_EQ(hephaestus::test::g_sdio_read_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_read_block_calls[0].block, 42u);
}

TEST_F(sdio_test, read_block_returns_ok_by_default)
{
    std::array<std::uint8_t, 512> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_read_block(0, buf.data());

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
}

TEST_F(sdio_test, read_block_fills_buffer_from_injected_data)
{
    hephaestus::test::g_sdio_read_data.resize(512, 0xAA);

    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_read_block(0, buf.data()), hephaestus::hal::sdio_error::ok);

    EXPECT_EQ(buf[0], 0xAA);
    EXPECT_EQ(buf[511], 0xAA);
}

TEST_F(sdio_test, read_block_returns_injected_error)
{
    hephaestus::test::g_sdio_read_status =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::crc_fail);

    std::array<std::uint8_t, 512> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_read_block(0, buf.data());

    EXPECT_EQ(result, hephaestus::hal::sdio_error::crc_fail);
}

// -- Single-block write tests --

TEST_F(sdio_test, write_block_records_call)
{
    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_write_block(100, buf.data()), hephaestus::hal::sdio_error::ok);

    ASSERT_EQ(hephaestus::test::g_sdio_write_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_write_block_calls[0].block, 100u);
}

TEST_F(sdio_test, write_block_returns_ok_by_default)
{
    std::array<std::uint8_t, 512> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_write_block(0, buf.data());

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
}

TEST_F(sdio_test, write_block_returns_injected_error)
{
    hephaestus::test::g_sdio_write_status =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::write_error);

    std::array<std::uint8_t, 512> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_write_block(0, buf.data());

    EXPECT_EQ(result, hephaestus::hal::sdio_error::write_error);
}

// -- Multi-block read tests --

TEST_F(sdio_test, read_blocks_records_call)
{
    std::array<std::uint8_t, 2048> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_read_blocks(10, buf.data(), 4),
              hephaestus::hal::sdio_error::ok);

    ASSERT_EQ(hephaestus::test::g_sdio_read_blocks_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_read_blocks_calls[0].block, 10u);
    EXPECT_EQ(hephaestus::test::g_sdio_read_blocks_calls[0].count, 4u);
}

TEST_F(sdio_test, read_blocks_returns_ok_by_default)
{
    std::array<std::uint8_t, 1024> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_read_blocks(0, buf.data(), 2);

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
}

TEST_F(sdio_test, read_blocks_fills_buffer_from_injected_data)
{
    hephaestus::test::g_sdio_read_data.resize(1024);
    for (std::size_t i = 0; i < 1024; ++i)
    {
        hephaestus::test::g_sdio_read_data[i] = static_cast<std::uint8_t>(i & 0xFF);
    }

    std::array<std::uint8_t, 1024> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_read_blocks(0, buf.data(), 2), hephaestus::hal::sdio_error::ok);

    EXPECT_EQ(buf[0], 0x00);
    EXPECT_EQ(buf[255], 0xFF);
    EXPECT_EQ(buf[512], 0x00);
}

TEST_F(sdio_test, read_blocks_returns_injected_error)
{
    hephaestus::test::g_sdio_read_status =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::timeout);

    std::array<std::uint8_t, 1024> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_read_blocks(0, buf.data(), 2);

    EXPECT_EQ(result, hephaestus::hal::sdio_error::timeout);
}

// -- Multi-block write tests --

TEST_F(sdio_test, write_blocks_records_call)
{
    std::array<std::uint8_t, 2048> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_write_blocks(200, buf.data(), 4),
              hephaestus::hal::sdio_error::ok);

    ASSERT_EQ(hephaestus::test::g_sdio_write_blocks_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_write_blocks_calls[0].block, 200u);
    EXPECT_EQ(hephaestus::test::g_sdio_write_blocks_calls[0].count, 4u);
}

TEST_F(sdio_test, write_blocks_returns_ok_by_default)
{
    std::array<std::uint8_t, 1024> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_write_blocks(0, buf.data(), 2);

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
}

TEST_F(sdio_test, write_blocks_returns_injected_error)
{
    hephaestus::test::g_sdio_write_status =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::bus_error);

    std::array<std::uint8_t, 1024> buf{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_write_blocks(0, buf.data(), 2);

    EXPECT_EQ(result, hephaestus::hal::sdio_error::bus_error);
}

// -- Card info tests --

TEST_F(sdio_test, get_card_info_returns_defaults)
{
    hephaestus::hal::sdio_card_info info{};
    hephaestus::hal::sdio_error result = hephaestus::hal::sdio_get_card_info(info);

    EXPECT_EQ(result, hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(info.rca, 0x1234u);
    EXPECT_EQ(info.block_count, 15523840u);
    EXPECT_EQ(info.block_size, 512u);
    EXPECT_TRUE(info.high_capacity);
    EXPECT_EQ(hephaestus::test::g_sdio_get_card_info_count, 1u);
}

TEST_F(sdio_test, get_card_info_returns_injected_values)
{
    hephaestus::test::g_sdio_rca = 0xABCD;
    hephaestus::test::g_sdio_block_count = 1000;
    hephaestus::test::g_sdio_block_size = 512;
    hephaestus::test::g_sdio_high_capacity = false;

    hephaestus::hal::sdio_card_info info{};
    EXPECT_EQ(hephaestus::hal::sdio_get_card_info(info), hephaestus::hal::sdio_error::ok);

    EXPECT_EQ(info.rca, 0xABCDu);
    EXPECT_EQ(info.block_count, 1000u);
    EXPECT_FALSE(info.high_capacity);
}

// -- Card present tests --

TEST_F(sdio_test, is_card_present_returns_true_by_default)
{
    EXPECT_TRUE(hephaestus::hal::sdio_is_card_present());
}

TEST_F(sdio_test, is_card_present_returns_injected_value)
{
    hephaestus::test::g_sdio_card_present = false;

    EXPECT_FALSE(hephaestus::hal::sdio_is_card_present());
}

// -- Reset test --

TEST_F(sdio_test, reset_clears_mock_state)
{
    hephaestus::test::g_sdio_init_count = 5;
    hephaestus::test::g_sdio_read_block_calls.push_back({1});
    hephaestus::test::g_sdio_write_block_calls.push_back({2});
    hephaestus::test::g_sdio_read_blocks_calls.push_back({3, 4});
    hephaestus::test::g_sdio_write_blocks_calls.push_back({5, 6});
    hephaestus::test::g_sdio_card_present = false;
    hephaestus::test::g_sdio_get_card_info_count = 3;

    hephaestus::test::reset_mock_state();

    EXPECT_EQ(hephaestus::test::g_sdio_init_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_sdio_read_block_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_sdio_write_block_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_sdio_read_blocks_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_sdio_write_blocks_calls.empty());
    EXPECT_TRUE(hephaestus::test::g_sdio_card_present);
    EXPECT_EQ(hephaestus::test::g_sdio_get_card_info_count, 0u);
}

// -- Sequence test --

TEST_F(sdio_test, init_then_read_then_write)
{
    hephaestus::hal::sdio_error init_result = hephaestus::hal::sdio_init();
    EXPECT_EQ(init_result, hephaestus::hal::sdio_error::ok);

    hephaestus::test::g_sdio_read_data.resize(512, 0x55);

    std::array<std::uint8_t, 512> read_buf{};
    hephaestus::hal::sdio_error read_result = hephaestus::hal::sdio_read_block(0, read_buf.data());
    EXPECT_EQ(read_result, hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(read_buf[0], 0x55);

    std::array<std::uint8_t, 512> write_buf{};
    std::memset(write_buf.data(), 0xBB, 512);
    hephaestus::hal::sdio_error write_result =
        hephaestus::hal::sdio_write_block(100000, write_buf.data());
    EXPECT_EQ(write_result, hephaestus::hal::sdio_error::ok);

    EXPECT_EQ(hephaestus::test::g_sdio_init_count, 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_read_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_write_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sdio_write_block_calls[0].block, 100000u);
}

TEST_F(sdio_test, transfer_mode_defaults_to_poll_and_can_switch)
{
    EXPECT_EQ(hephaestus::hal::sdio_get_transfer_mode(), hephaestus::hal::sdio_transfer_mode::poll);
    hephaestus::hal::sdio_set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma);
    EXPECT_EQ(hephaestus::hal::sdio_get_transfer_mode(), hephaestus::hal::sdio_transfer_mode::dma);
    EXPECT_EQ(hephaestus::test::g_sdio_dma_fallback_count, 0u);
}

TEST_F(sdio_test, dma_fail_once_increments_fallback_and_succeeds)
{
    hephaestus::hal::sdio_set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma);
    hephaestus::test::g_sdio_dma_fail_once = true;
    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sdio_read_block(3, buf.data()), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(hephaestus::hal::sdio_dma_fallback_count(), 1u);
    EXPECT_FALSE(hephaestus::test::g_sdio_dma_fail_once);
}
