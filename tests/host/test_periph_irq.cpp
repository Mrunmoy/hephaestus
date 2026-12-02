// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/periph_irq.hpp"
#include "mock_registers.hpp"

#include <gtest/gtest.h>

// ── fixture ──────────────────────────────────────────────────
class periph_irq_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        hephaestus::test::reset_mock_state();
    }
};

// ── cases ────────────────────────────────────────────────────
TEST_F(periph_irq_test, dispatch_calls_handlers_in_fixed_order)
{
    hephaestus::test::g_claim_sdio = true;
    EXPECT_TRUE(hephaestus::hal::periph_irq_dispatch(56u));
    ASSERT_EQ(hephaestus::test::g_periph_irq_order.size(), 7u);
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[0], "uart");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[1], "gem");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[2], "spi");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[3], "i2c");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[4], "dma");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[5], "usb");
    EXPECT_STREQ(hephaestus::test::g_periph_irq_order[6], "sdio");
}

TEST_F(periph_irq_test, dispatch_returns_false_when_nobody_claims)
{
    EXPECT_FALSE(hephaestus::hal::periph_irq_dispatch(99u));
    EXPECT_EQ(hephaestus::test::g_periph_irq_order.size(), 7u);
}

TEST_F(periph_irq_test, dispatch_true_if_any_handler_claims)
{
    hephaestus::test::g_claim_gem = true;
    EXPECT_TRUE(hephaestus::hal::periph_irq_dispatch(54u));
}
