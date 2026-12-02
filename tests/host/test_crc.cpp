// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/crc.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class crc_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(crc_test, init_increments_call_count)
{
    EXPECT_EQ(hephaestus::hal::crc_init(), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(hephaestus::test::g_crc_init_count, 1u);
}

TEST_F(crc_test, init_returns_ok_by_default)
{
    std::int32_t result = hephaestus::hal::crc_init();

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
}

TEST_F(crc_test, init_returns_injected_error)
{
    hephaestus::test::g_crc_init_return_code = ::hephaestus::hal::error::k_no_sys;

    std::int32_t result = hephaestus::hal::crc_init();

    EXPECT_EQ(result, ::hephaestus::hal::error::k_no_sys);
}

TEST_F(crc_test, reset_increments_call_count)
{
    hephaestus::hal::crc_reset();

    EXPECT_EQ(hephaestus::test::g_crc_reset_count, 1u);
}

TEST_F(crc_test, accumulate_records_input)
{
    EXPECT_EQ(hephaestus::hal::crc_accumulate(0x12345678), 0u);

    ASSERT_EQ(hephaestus::test::g_crc_accumulate_inputs.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_crc_accumulate_inputs[0], 0x12345678u);
}

TEST_F(crc_test, accumulate_returns_injected_result)
{
    hephaestus::test::g_crc_accumulate_result = 0xAABBCCDD;

    std::uint32_t result = hephaestus::hal::crc_accumulate(0x00000001);

    EXPECT_EQ(result, 0xAABBCCDDu);
}

TEST_F(crc_test, multiple_accumulate_records_all_inputs)
{
    EXPECT_EQ(hephaestus::hal::crc_accumulate(0x11111111), 0u);
    EXPECT_EQ(hephaestus::hal::crc_accumulate(0x22222222), 0u);
    EXPECT_EQ(hephaestus::hal::crc_accumulate(0x33333333), 0u);

    ASSERT_EQ(hephaestus::test::g_crc_accumulate_inputs.size(), 3u);
    EXPECT_EQ(hephaestus::test::g_crc_accumulate_inputs[0], 0x11111111u);
    EXPECT_EQ(hephaestus::test::g_crc_accumulate_inputs[1], 0x22222222u);
    EXPECT_EQ(hephaestus::test::g_crc_accumulate_inputs[2], 0x33333333u);
}

TEST_F(crc_test, compute_records_buffer_and_length)
{
    const std::uint32_t data[] = {0x01, 0x02, 0x03};
    EXPECT_EQ(hephaestus::hal::crc_compute(data, 3), 0u);

    EXPECT_EQ(hephaestus::test::g_crc_compute_length, 3u);
    ASSERT_EQ(hephaestus::test::g_crc_compute_inputs.size(), 3u);
    EXPECT_EQ(hephaestus::test::g_crc_compute_inputs[0], 0x01u);
    EXPECT_EQ(hephaestus::test::g_crc_compute_inputs[1], 0x02u);
    EXPECT_EQ(hephaestus::test::g_crc_compute_inputs[2], 0x03u);
}

TEST_F(crc_test, compute_returns_injected_result)
{
    hephaestus::test::g_crc_compute_result = 0xDEADBEEF;

    const std::uint32_t data[] = {0x00};
    std::uint32_t result = hephaestus::hal::crc_compute(data, 1);

    EXPECT_EQ(result, 0xDEADBEEFu);
}

TEST_F(crc_test, compute_with_zero_length)
{
    hephaestus::test::g_crc_compute_result = 0xFFFFFFFF;

    std::uint32_t result = hephaestus::hal::crc_compute(nullptr, 0);

    EXPECT_EQ(result, 0xFFFFFFFFu);
    EXPECT_EQ(hephaestus::test::g_crc_compute_length, 0u);
    EXPECT_TRUE(hephaestus::test::g_crc_compute_inputs.empty());
}

TEST_F(crc_test, deinit_increments_call_count)
{
    hephaestus::hal::crc_deinit();

    EXPECT_EQ(hephaestus::test::g_crc_deinit_count, 1u);
}

TEST_F(crc_test, reset_clears_mock_state)
{
    hephaestus::test::g_crc_init_count = 5;
    hephaestus::test::g_crc_reset_count = 3;
    hephaestus::test::g_crc_deinit_count = 2;
    hephaestus::test::g_crc_accumulate_inputs.push_back(42);
    hephaestus::test::g_crc_accumulate_result = 0xFF;
    hephaestus::test::g_crc_compute_inputs.push_back(99);
    hephaestus::test::g_crc_compute_length = 10;
    hephaestus::test::g_crc_compute_result = 0xAA;
    hephaestus::test::g_crc_init_return_code = -1;

    hephaestus::test::reset_mock_state();

    EXPECT_EQ(hephaestus::test::g_crc_init_count, 0u);
    EXPECT_EQ(hephaestus::test::g_crc_reset_count, 0u);
    EXPECT_EQ(hephaestus::test::g_crc_deinit_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_crc_accumulate_inputs.empty());
    EXPECT_EQ(hephaestus::test::g_crc_accumulate_result, 0u);
    EXPECT_TRUE(hephaestus::test::g_crc_compute_inputs.empty());
    EXPECT_EQ(hephaestus::test::g_crc_compute_length, 0u);
    EXPECT_EQ(hephaestus::test::g_crc_compute_result, 0u);
    EXPECT_EQ(hephaestus::test::g_crc_init_return_code, 0);
}

TEST_F(crc_test, rcc_enable_records_crc_clock)
{
    hephaestus::hal::rcc_enable_crc_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "crc");
}

TEST_F(crc_test, rcc_disable_records_crc_clock)
{
    hephaestus::hal::rcc_disable_crc_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "crc");
}
