// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file time_span.hpp
/// @brief Wrap-safe microsecond spans for a 32-bit clock_us() and for a 64-bit monotonic clock.

#include <cstdint>

namespace hephaestus::hal
{

/// clock_us() is a uint32 and wraps after 2^32 microseconds, about 71.6 minutes.
inline constexpr std::uint64_t k_us_per_u32_wrap = 0x100000000ULL;

/// One sample of a uint32 clock. Correct across a single wrap. A span of 2^32
/// microseconds or more aliases to the low 32 bits and must be accumulated.
[[nodiscard]] constexpr std::uint32_t us_since(std::uint32_t earlier, std::uint32_t later) noexcept
{
    return static_cast<std::uint32_t>(later - earlier);
}

constexpr void accumulate_us(std::uint64_t& total, std::uint32_t earlier,
                             std::uint32_t later) noexcept
{
    total += us_since(earlier, later);
}

/// Elapsed time between two monotonic_clock readings.
/// A zero-extended uint32 clock wraps inside the low 32 bits. A true uint64
/// clock is subtracted directly. A backwards 64-bit step yields 0 so a caller
/// falls through to its poll bound instead of treating the step as a timeout.
[[nodiscard]] constexpr std::uint64_t elapsed_us(std::uint64_t earlier,
                                                 std::uint64_t later) noexcept
{
    if (later >= earlier)
    {
        return later - earlier;
    }
    if (earlier < k_us_per_u32_wrap && later < k_us_per_u32_wrap)
    {
        return (later + k_us_per_u32_wrap) - earlier;
    }
    return 0U;
}

/// IRQ count for a TTC interval timer. interval_clocks is the match value plus
/// one (UG585 interval mode). prescaled_hz is the clock after the prescaler.
[[nodiscard]] constexpr std::uint64_t ttc_irq_expect(std::uint64_t elapsed,
                                                     std::uint32_t prescaled_hz,
                                                     std::uint32_t interval_clocks) noexcept
{
    if (interval_clocks == 0U || prescaled_hz == 0U)
    {
        return 0U;
    }
    return (elapsed * static_cast<std::uint64_t>(prescaled_hz)) /
           (static_cast<std::uint64_t>(interval_clocks) * 1000000ULL);
}

/// The endurance suite accepts two percent, matching the historical slack of expect/50.
[[nodiscard]] constexpr bool ttc_count_matches(std::uint32_t irqs, std::uint64_t expect) noexcept
{
    const std::uint64_t slack = expect / 50ULL;
    const std::uint64_t got = irqs;
    const std::uint64_t hi = expect + (slack == 0ULL ? 1ULL : slack);
    return (got + slack) >= expect && got <= hi;
}

} // namespace hephaestus::hal
