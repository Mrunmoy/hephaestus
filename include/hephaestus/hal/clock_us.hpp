// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file clock_us.hpp
/// @brief Microsecond delay and time base.

// Free-running microsecond clock (TIM5 on STM32F4). No DWT.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Init TIM5 as 1 MHz free-running up-counter (32-bit). Idempotent.
// ── time ─────────────────────────────────────────────────────
void clock_us_init();

/// @brief Microseconds since clock_us_init (wraps ~71 minutes).
/// @return The time value.
[[nodiscard]] std::uint32_t clock_us();

} // namespace hal
} // namespace hephaestus
