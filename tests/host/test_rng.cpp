// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rng.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class rng_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(rng_test, init_increments_call_count)
{
    EXPECT_EQ(hephaestus::hal::rng_init(), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(hephaestus::test::g_rng_init_count, 1u);
}

TEST_F(rng_test, init_returns_ok_by_default)
{
    std::int32_t result = hephaestus::hal::rng_init();

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
}

TEST_F(rng_test, init_returns_injected_error)
{
    hephaestus::test::g_rng_init_return_code = ::hephaestus::hal::error::k_no_sys;

    std::int32_t result = hephaestus::hal::rng_init();

    EXPECT_EQ(result, ::hephaestus::hal::error::k_no_sys);
}

TEST_F(rng_test, read_returns_injected_value)
{
    hephaestus::test::g_rng_values.push_back(0xDEADBEEF);

    std::uint32_t value = 0;
    std::int32_t result = hephaestus::hal::rng_read(value);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(value, 0xDEADBEEF);
    EXPECT_EQ(hephaestus::test::g_rng_read_count, 1u);
}

TEST_F(rng_test, read_returns_injected_error)
{
    hephaestus::test::g_rng_read_return_code = ::hephaestus::hal::error::k_io;

    std::uint32_t value = 0x12345678;
    std::int32_t result = hephaestus::hal::rng_read(value);

    EXPECT_EQ(result, ::hephaestus::hal::error::k_io);
    // value should be unchanged on error
    EXPECT_EQ(value, 0x12345678u);
}

TEST_F(rng_test, multiple_reads_return_sequential_values)
{
    hephaestus::test::g_rng_values.push_back(0x11111111);
    hephaestus::test::g_rng_values.push_back(0x22222222);
    hephaestus::test::g_rng_values.push_back(0x33333333);

    std::uint32_t v1 = 0, v2 = 0, v3 = 0;
    EXPECT_EQ(hephaestus::hal::rng_read(v1), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::rng_read(v2), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::rng_read(v3), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(v1, 0x11111111u);
    EXPECT_EQ(v2, 0x22222222u);
    EXPECT_EQ(v3, 0x33333333u);
    EXPECT_EQ(hephaestus::test::g_rng_read_count, 3u);
}

TEST_F(rng_test, read_beyond_injected_values_returns_zero)
{
    hephaestus::test::g_rng_values.push_back(0xCAFEBABE);

    std::uint32_t v1 = 0, v2 = 0;
    EXPECT_EQ(hephaestus::hal::rng_read(v1), ::hephaestus::hal::error::k_ok);
    EXPECT_EQ(hephaestus::hal::rng_read(v2), ::hephaestus::hal::error::k_ok);

    EXPECT_EQ(v1, 0xCAFEBABEu);
    EXPECT_EQ(v2, 0u);
}

TEST_F(rng_test, deinit_increments_call_count)
{
    hephaestus::hal::rng_deinit();

    EXPECT_EQ(hephaestus::test::g_rng_deinit_count, 1u);
}

TEST_F(rng_test, reset_clears_mock_state)
{
    hephaestus::test::g_rng_init_count = 5;
    hephaestus::test::g_rng_read_count = 3;
    hephaestus::test::g_rng_deinit_count = 2;
    hephaestus::test::g_rng_values.push_back(42);
    hephaestus::test::g_rng_read_pos = 1;
    hephaestus::test::g_rng_read_return_code = -5;
    hephaestus::test::g_rng_init_return_code = -1;

    hephaestus::test::reset_mock_state();

    EXPECT_EQ(hephaestus::test::g_rng_init_count, 0u);
    EXPECT_EQ(hephaestus::test::g_rng_read_count, 0u);
    EXPECT_EQ(hephaestus::test::g_rng_deinit_count, 0u);
    EXPECT_TRUE(hephaestus::test::g_rng_values.empty());
    EXPECT_EQ(hephaestus::test::g_rng_read_pos, 0u);
    EXPECT_EQ(hephaestus::test::g_rng_read_return_code, 0);
    EXPECT_EQ(hephaestus::test::g_rng_init_return_code, 0);
}

TEST_F(rng_test, rcc_enable_records_rng_clock)
{
    hephaestus::hal::rcc_enable_rng_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_enable_calls[0].peripheral, "rng");
}

TEST_F(rng_test, rcc_disable_records_rng_clock)
{
    hephaestus::hal::rcc_disable_rng_clock();

    ASSERT_EQ(hephaestus::test::g_rcc_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_rcc_disable_calls[0].peripheral, "rng");
}
