// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gem_phy.hpp
/// @brief GEM MDIO access to the board PHY.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Board-linked GEM PHY bring-up after MDIO address discovery. Prefer 100M FD (advertise /
/// force) so SLCR GEM0 TX refclk stays aligned.
/// @param phy_addr PHY address.
// ── control ──────────────────────────────────────────────────
void gem_phy_prefer100(std::uint8_t phy_addr);

/// @brief Speed code: 0=10M, 1=100M, 2=1G. Returns false if status unreadable.
/// @param phy_addr PHY address.
/// @param speed_code PHY speed code.
/// @param full_duplex True for full duplex.
// ── status ───────────────────────────────────────────────────
[[nodiscard]] bool gem_phy_read_speed_duplex(std::uint8_t phy_addr, std::uint16_t* speed_code,
                                             bool* full_duplex);
} // namespace hal
} // namespace hephaestus
