// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gem_mac.hpp
/// @brief GEM MAC address registers.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
// ── address ──────────────────────────────────────────────────
/// @brief Board-linked GEM SpecAddr1 words (little-endian packing matches Cadence GEM).
/// @return The lower four bytes of the MAC address.
[[nodiscard]] std::uint32_t gem_mac_bot();
/// @brief Return the upper bytes of the MAC address.
/// @return The upper two bytes of the MAC address.
[[nodiscard]] std::uint32_t gem_mac_top();
} // namespace hal
} // namespace hephaestus
