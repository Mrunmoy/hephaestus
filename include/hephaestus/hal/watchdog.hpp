// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file watchdog.hpp
/// @brief Independent watchdog.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Watchdog clock prescaler.
// ── types ────────────────────────────────────────────────────
enum class watchdog_prescaler : std::uint8_t
{
    div4 = 0,
    div8 = 1,
    div16 = 2,
    div32 = 3,
    div64 = 4,
    div128 = 5,
    div256 = 6
};

/// @brief Watchdog configuration.
struct watchdog_config
{
    watchdog_prescaler prescaler;
    /// @brief 0-4095 (12-bit).
    std::uint16_t reload_value;
};

/// @brief Initialize watchdog.
/// @param config Peripheral configuration.
// ── control ──────────────────────────────────────────────────
void watchdog_init(const watchdog_config& config);
/// @brief Reload the watchdog so it does not reset.
void watchdog_feed();

} // namespace hal
} // namespace hephaestus
