// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/time_span.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace
{

constexpr std::uint32_t k_ttc_prescaled_hz = 846354U;
constexpr std::uint32_t k_ttc_interval_clocks = 847U;

TEST(TimeSpanTest, UnsignedDeltaCoversOne32BitWrap)
{
    EXPECT_EQ(hephaestus::hal::us_since(0U, 0U), 0U);
    EXPECT_EQ(hephaestus::hal::us_since(100U, 250U), 150U);
    EXPECT_EQ(hephaestus::hal::us_since(0xFFFFFFF0U, 0x10U), 0x20U);
    EXPECT_EQ(hephaestus::hal::us_since(0xFFFFFFFFU, 0U), 1U);
}

TEST(TimeSpanTest, SeventyOneMinuteBoundaryDoesNotAliasToZero)
{
    std::uint64_t total = 0U;
    hephaestus::hal::accumulate_us(total, 0U, 0xFFFFFFFFU);
    hephaestus::hal::accumulate_us(total, 0xFFFFFFFFU, 0U);
    EXPECT_EQ(total, hephaestus::hal::k_us_per_u32_wrap);

    const std::uint64_t just_under = hephaestus::hal::ttc_irq_expect(
        hephaestus::hal::k_us_per_u32_wrap - 1ULL, k_ttc_prescaled_hz, k_ttc_interval_clocks);
    const std::uint64_t at_wrap = hephaestus::hal::ttc_irq_expect(
        hephaestus::hal::k_us_per_u32_wrap, k_ttc_prescaled_hz, k_ttc_interval_clocks);
    EXPECT_EQ(just_under, 4291691ULL);
    EXPECT_EQ(at_wrap, 4291691ULL);
    EXPECT_EQ(hephaestus::hal::us_since(0U, 0U), 0U);
    EXPECT_NE(hephaestus::hal::us_since(0U, 0U), total);
}

TEST(TimeSpanTest, EightHourAndTwentyFourHourExpectationsUseTheFullWindow)
{
    constexpr std::uint64_t k_eight_hours_us = 8ULL * 60ULL * 60ULL * 1000000ULL;
    constexpr std::uint64_t k_twenty_four_hours_us = 24ULL * 60ULL * 60ULL * 1000000ULL;
    EXPECT_EQ(hephaestus::hal::ttc_irq_expect(k_eight_hours_us, k_ttc_prescaled_hz,
                                              k_ttc_interval_clocks),
              28778034ULL);
    EXPECT_EQ(hephaestus::hal::ttc_irq_expect(k_twenty_four_hours_us, k_ttc_prescaled_hz,
                                              k_ttc_interval_clocks),
              86334103ULL);

    const std::uint32_t aliased =
        hephaestus::hal::us_since(0U, static_cast<std::uint32_t>(k_eight_hours_us));
    const std::uint64_t aliased_expect =
        hephaestus::hal::ttc_irq_expect(aliased, k_ttc_prescaled_hz, k_ttc_interval_clocks);
    EXPECT_NE(aliased_expect, 28778034ULL);

    constexpr std::uint64_t k_soak_window_us = 28814280000ULL;
    const std::uint64_t soak_expect = hephaestus::hal::ttc_irq_expect(
        k_soak_window_us, k_ttc_prescaled_hz, k_ttc_interval_clocks);
    EXPECT_TRUE(hephaestus::hal::ttc_count_matches(28788838U, soak_expect));
    EXPECT_FALSE(hephaestus::hal::ttc_count_matches(28788838U, 3038683ULL));
}

TEST(TimeSpanTest, ElapsedUsTreatsAZeroExtendedClockWrapAsOneEpoch)
{
    EXPECT_EQ(hephaestus::hal::elapsed_us(0xFFFFFFF0ULL, 0x10ULL), 0x20ULL);
    EXPECT_EQ(hephaestus::hal::elapsed_us(10ULL, 40ULL), 30ULL);
    EXPECT_EQ(hephaestus::hal::elapsed_us(0x100000010ULL, 0x100000000ULL), 0ULL);
}

} // namespace
