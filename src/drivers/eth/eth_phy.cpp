// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/eth_phy.hpp"

namespace hephaestus::drivers
{

std::int32_t phy_read_id(mdio_port& mdio, std::uint8_t phy_addr, std::uint32_t& out_id) noexcept
{
    out_id = 0U;
    std::uint16_t id1 = 0U;
    std::uint16_t id2 = 0U;
    const std::int32_t rc1 = mdio.mdio_read(phy_addr, k_phy_reg_id1, id1);
    if (rc1 != hal::error::k_ok)
    {
        return rc1;
    }
    const std::int32_t rc2 = mdio.mdio_read(phy_addr, k_phy_reg_id2, id2);
    if (rc2 != hal::error::k_ok)
    {
        return rc2;
    }
    // An absent PHY leaves MDIO pulled up (all ones); a held-in-reset PHY can read as zero.
    if ((id1 == 0xFFFFU && id2 == 0xFFFFU) || (id1 == 0U && id2 == 0U))
    {
        return hal::error::k_no_entry;
    }
    out_id = (static_cast<std::uint32_t>(id1) << 16U) | id2;
    return hal::error::k_ok;
}

std::int32_t phy_soft_reset(mdio_port& mdio, std::uint8_t phy_addr, core::monotonic_clock& clock,
                            std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    const std::int32_t wr = mdio.mdio_write(phy_addr, k_phy_reg_bmcr, k_bmcr_reset);
    if (wr != hal::error::k_ok)
    {
        return wr;
    }
    const std::uint64_t start = clock.now_us();
    for (std::uint32_t poll = 0U; poll < max_polls; ++poll)
    {
        std::uint16_t bmcr = 0U;
        const std::int32_t rd = mdio.mdio_read(phy_addr, k_phy_reg_bmcr, bmcr);
        if (rd != hal::error::k_ok)
        {
            return rd;
        }
        if ((bmcr & k_bmcr_reset) == 0U)
        {
            return hal::error::k_ok;
        }
        if ((clock.now_us() - start) >= timeout_us)
        {
            break;
        }
    }
    return hal::error::k_timed_out;
}

std::int32_t phy_start_autoneg(mdio_port& mdio, std::uint8_t phy_addr) noexcept
{
    const std::uint16_t anar =
        k_an_10_half | k_an_10_full | k_an_100_half | k_an_100_full | k_an_selector_8023;
    const std::int32_t wr = mdio.mdio_write(phy_addr, k_phy_reg_anar, anar);
    if (wr != hal::error::k_ok)
    {
        return wr;
    }
    return mdio.mdio_write(phy_addr, k_phy_reg_bmcr,
                           static_cast<std::uint16_t>(k_bmcr_an_enable | k_bmcr_an_restart));
}

std::int32_t phy_read_link(mdio_port& mdio, std::uint8_t phy_addr, phy_link_status& out) noexcept
{
    out = phy_link_status{};
    std::uint16_t bmsr = 0U;
    for (std::uint32_t i = 0U; i < 2U; ++i)
    {
        const std::int32_t rc = mdio.mdio_read(phy_addr, k_phy_reg_bmsr, bmsr);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    if ((bmsr & k_bmsr_link) == 0U)
    {
        return hal::error::k_ok;
    }
    std::uint16_t bmcr = 0U;
    const std::int32_t rc_bmcr = mdio.mdio_read(phy_addr, k_phy_reg_bmcr, bmcr);
    if (rc_bmcr != hal::error::k_ok)
    {
        return rc_bmcr;
    }
    if ((bmcr & k_bmcr_an_enable) == 0U)
    {
        out.up = true;
        out.speed_100 = (bmcr & k_bmcr_speed100) != 0U;
        out.full_duplex = (bmcr & k_bmcr_full_duplex) != 0U;
        return hal::error::k_ok;
    }
    if ((bmsr & k_bmsr_an_complete) == 0U)
    {
        return hal::error::k_ok;
    }
    std::uint16_t anar = 0U;
    std::uint16_t anlpar = 0U;
    const std::int32_t rc_a = mdio.mdio_read(phy_addr, k_phy_reg_anar, anar);
    if (rc_a != hal::error::k_ok)
    {
        return rc_a;
    }
    const std::int32_t rc_l = mdio.mdio_read(phy_addr, k_phy_reg_anlpar, anlpar);
    if (rc_l != hal::error::k_ok)
    {
        return rc_l;
    }
    out = phy_resolve_autoneg(anar, anlpar);
    return hal::error::k_ok;
}

} // namespace hephaestus::drivers
