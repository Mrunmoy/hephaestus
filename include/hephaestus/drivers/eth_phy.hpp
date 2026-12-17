// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file eth_phy.hpp
/// @brief IEEE 802.3 clause 22 PHY helpers over an injected MDIO port (IEEE 802.3-2018 §22.2.4).
///
/// Only the standard registers (BMCR, BMSR, PHYID, ANAR, ANLPAR) are used, so the helpers work
/// for any clause 22 PHY. Vendor registers, strap checks, and PHY addresses are board policy and
/// stay out of this file.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Clause 22 management port implemented by a MAC driver.
class mdio_port
{
public:
    [[nodiscard]] virtual std::int32_t mdio_read(std::uint8_t phy_addr, std::uint8_t reg,
                                                 std::uint16_t& out) noexcept = 0;
    [[nodiscard]] virtual std::int32_t mdio_write(std::uint8_t phy_addr, std::uint8_t reg,
                                                  std::uint16_t value) noexcept = 0;

protected:
    ~mdio_port() noexcept = default;
};

// ── Clause 22 registers and bits ─────────────────────────────
inline constexpr std::uint8_t k_phy_reg_bmcr = 0U;
inline constexpr std::uint8_t k_phy_reg_bmsr = 1U;
inline constexpr std::uint8_t k_phy_reg_id1 = 2U;
inline constexpr std::uint8_t k_phy_reg_id2 = 3U;
inline constexpr std::uint8_t k_phy_reg_anar = 4U;
inline constexpr std::uint8_t k_phy_reg_anlpar = 5U;

inline constexpr std::uint16_t k_bmcr_reset = 1U << 15U;
inline constexpr std::uint16_t k_bmcr_speed100 = 1U << 13U;
inline constexpr std::uint16_t k_bmcr_an_enable = 1U << 12U;
inline constexpr std::uint16_t k_bmcr_an_restart = 1U << 9U;
inline constexpr std::uint16_t k_bmcr_full_duplex = 1U << 8U;

inline constexpr std::uint16_t k_bmsr_an_complete = 1U << 5U;
inline constexpr std::uint16_t k_bmsr_link = 1U << 2U;

inline constexpr std::uint16_t k_an_10_half = 1U << 5U;
inline constexpr std::uint16_t k_an_10_full = 1U << 6U;
inline constexpr std::uint16_t k_an_100_half = 1U << 7U;
inline constexpr std::uint16_t k_an_100_full = 1U << 8U;
inline constexpr std::uint16_t k_an_selector_8023 = 0x0001U;

/// @brief Resolved link state.
struct phy_link_status
{
    bool up{false};
    bool speed_100{false};
    bool full_duplex{false};
};

/// @brief Read the 32-bit PHY identifier (ID1 << 16 | ID2).
/// @return k_ok, k_no_entry when no PHY answers (all ones or all zeros), or an MDIO error.
[[nodiscard]] std::int32_t phy_read_id(mdio_port& mdio, std::uint8_t phy_addr,
                                       std::uint32_t& out_id) noexcept;

/// @brief Set BMCR.RESET and wait, bounded, for the PHY to clear it.
[[nodiscard]] std::int32_t phy_soft_reset(mdio_port& mdio, std::uint8_t phy_addr,
                                          core::monotonic_clock& clock, std::uint64_t timeout_us,
                                          std::uint32_t max_polls) noexcept;

/// @brief Advertise 10/100 half/full duplex and restart auto-negotiation.
[[nodiscard]] std::int32_t phy_start_autoneg(mdio_port& mdio, std::uint8_t phy_addr) noexcept;

/// @brief Pick the highest common ability from ANAR and ANLPAR (IEEE 802.3 Annex 28B.3).
[[nodiscard]] constexpr phy_link_status phy_resolve_autoneg(std::uint16_t anar,
                                                            std::uint16_t anlpar) noexcept
{
    const std::uint16_t common = static_cast<std::uint16_t>(anar & anlpar);
    phy_link_status s{};
    s.up = true;
    if ((common & k_an_100_full) != 0U)
    {
        s.speed_100 = true;
        s.full_duplex = true;
    }
    else if ((common & k_an_100_half) != 0U)
    {
        s.speed_100 = true;
    }
    else if ((common & k_an_10_full) != 0U)
    {
        s.full_duplex = true;
    }
    else if ((common & k_an_10_half) == 0U)
    {
        s.up = false;
    }
    return s;
}

/// @brief Read link state. BMSR.LINK latches low, so BMSR is read twice. With auto-negotiation
///        enabled the link counts as up only after AN completes with a common ability; with it
///        disabled, speed and duplex come from BMCR.
[[nodiscard]] std::int32_t phy_read_link(mdio_port& mdio, std::uint8_t phy_addr,
                                         phy_link_status& out) noexcept;

} // namespace hephaestus::drivers
