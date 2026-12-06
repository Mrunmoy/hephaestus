// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sd_spi.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

#include <array>

// ── fixture ──────────────────────────────────────────────────
class sd_spi_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(sd_spi_test, init_increments_call_count)
{
    EXPECT_EQ(hephaestus::hal::sd_spi_init(), hephaestus::hal::sdio_error::ok);
    EXPECT_EQ(hephaestus::test::g_sd_spi_init_count, 1u);
}

TEST_F(sd_spi_test, init_returns_injected_error)
{
    hephaestus::test::g_sd_spi_init_return_code =
        static_cast<std::int32_t>(hephaestus::hal::sdio_error::no_card);
    EXPECT_EQ(hephaestus::hal::sd_spi_init(), hephaestus::hal::sdio_error::no_card);
}

TEST_F(sd_spi_test, read_block_records_call_and_fills_buffer)
{
    hephaestus::test::g_sd_spi_read_data.assign(512, 0x5A);
    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sd_spi_read_block(7, buf.data()), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(hephaestus::test::g_sd_spi_read_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sd_spi_read_block_calls[0].block, 7u);
    EXPECT_EQ(buf[0], 0x5A);
    EXPECT_EQ(buf[511], 0x5A);
}

TEST_F(sd_spi_test, write_block_records_call)
{
    std::array<std::uint8_t, 512> buf{};
    EXPECT_EQ(hephaestus::hal::sd_spi_write_block(9, buf.data()), hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(hephaestus::test::g_sd_spi_write_block_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sd_spi_write_block_calls[0].block, 9u);
}

TEST_F(sd_spi_test, multi_block_read_records_count)
{
    std::array<std::uint8_t, 1024> buf{};
    EXPECT_EQ(hephaestus::hal::sd_spi_read_blocks(3, buf.data(), 2),
              hephaestus::hal::sdio_error::ok);
    ASSERT_EQ(hephaestus::test::g_sd_spi_read_blocks_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_sd_spi_read_blocks_calls[0].block, 3u);
    EXPECT_EQ(hephaestus::test::g_sd_spi_read_blocks_calls[0].count, 2u);
}

TEST_F(sd_spi_test, get_card_info_reports_mock_capacity)
{
    hephaestus::test::g_sd_spi_high_capacity = true;
    hephaestus::test::g_sd_spi_block_count = 1000;
    hephaestus::hal::sdio_card_info info{};
    EXPECT_EQ(hephaestus::hal::sd_spi_get_card_info(info), hephaestus::hal::sdio_error::ok);
    EXPECT_TRUE(info.high_capacity);
    EXPECT_EQ(info.block_count, 1000u);
    EXPECT_EQ(info.block_size, 512u);
}

TEST_F(sd_spi_test, card_present_follows_mock_flag)
{
    EXPECT_TRUE(hephaestus::hal::sd_spi_is_card_present());
    hephaestus::test::g_sd_spi_card_present = false;
    EXPECT_FALSE(hephaestus::hal::sd_spi_is_card_present());
}
