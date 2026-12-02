// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "uart_tx_ring.hpp"

#include <gtest/gtest.h>

// ── cases ────────────────────────────────────────────────────
TEST(uart_tx_ring, fifo_order)
{
    hephaestus::hal::uart_tx_ring ring;
    EXPECT_TRUE(ring.empty());
    EXPECT_TRUE(ring.push(0x11));
    EXPECT_TRUE(ring.push(0x22));
    std::uint8_t byte = 0;
    EXPECT_TRUE(ring.pop(&byte));
    EXPECT_EQ(byte, 0x11);
    EXPECT_TRUE(ring.pop(&byte));
    EXPECT_EQ(byte, 0x22);
    EXPECT_TRUE(ring.empty());
    EXPECT_FALSE(ring.pop(&byte));
}

TEST(uart_tx_ring, full_rejects_until_pop)
{
    hephaestus::hal::uart_tx_ring ring;
    for (std::uint32_t i = 0; i < hephaestus::hal::uart_tx_ring::k_size - 1u; ++i)
    {
        ASSERT_TRUE(ring.push(static_cast<std::uint8_t>(i)));
    }
    EXPECT_TRUE(ring.full());
    EXPECT_FALSE(ring.push(0xFF));
    std::uint8_t byte = 0;
    EXPECT_TRUE(ring.pop(&byte));
    EXPECT_EQ(byte, 0);
    EXPECT_TRUE(ring.push(0xFF));
}
