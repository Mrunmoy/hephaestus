// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gic_spi.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class gic_spi_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(gic_spi_test, enable_records_irq_and_priority)
{
    hephaestus::hal::gic_spi_enable(54u, 0xA0u);
    ASSERT_EQ(hephaestus::test::g_gic_spi_enable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gic_spi_enable_calls[0].irq, 54u);
    EXPECT_EQ(hephaestus::test::g_gic_spi_enable_calls[0].priority, 0xA0u);
    EXPECT_GE(hephaestus::test::g_gic_ensure_ready_count, 1u);
}

TEST_F(gic_spi_test, enable_brings_up_gic_first)
{
    EXPECT_EQ(hephaestus::test::g_gic_ensure_ready_count, 0u);
    hephaestus::hal::gic_ensure_ready();
    EXPECT_EQ(hephaestus::test::g_gic_ensure_ready_count, 1u);
    hephaestus::hal::gic_spi_enable(70u, 0xA0u);
    EXPECT_GE(hephaestus::test::g_gic_ensure_ready_count, 2u);
}

TEST_F(gic_spi_test, disable_records_irq)
{
    hephaestus::hal::gic_spi_disable(58u);
    ASSERT_EQ(hephaestus::test::g_gic_spi_disable_calls.size(), 1u);
    EXPECT_EQ(hephaestus::test::g_gic_spi_disable_calls[0].irq, 58u);
}
