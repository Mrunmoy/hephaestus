// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// PYNQ-Z2 board MAC + Realtek RTL8211E PHY hooks for GEM0 validation.

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gem.hpp"
#include "hephaestus/hal/gem_mac.hpp"
#include "hephaestus/hal/gem_phy.hpp"
#include "hephaestus/hal/timer.hpp"

#include <cstdint>

namespace
{

constexpr std::uint8_t k_reg_bmcr = 0U;
constexpr std::uint8_t k_reg_bmsr = 1U;
constexpr std::uint8_t k_reg_anar = 4U;
constexpr std::uint8_t k_reg_gbcr = 9U;
constexpr std::uint8_t k_reg_physr = 17U;

constexpr std::uint16_t k_gbcr_adv1000_full = 1U << 9U;
constexpr std::uint16_t k_gbcr_adv1000_half = 1U << 8U;
constexpr std::uint16_t k_bmcr_an_enable = 1U << 12U;
constexpr std::uint16_t k_bmcr_an_restart = 1U << 9U;
constexpr std::uint16_t k_bmcr_duplex = 1U << 8U;
constexpr std::uint16_t k_bmcr_reset = 1U << 15U;
constexpr std::uint16_t k_bmsr_link = 1U << 2U;
constexpr std::uint16_t k_bmsr_an_complete = 1U << 5U;

constexpr std::uint16_t k_anar_selector = 0x0001U;
constexpr std::uint16_t k_anar100_full = 1U << 8U;
constexpr std::uint16_t k_anar_pause = 1U << 10U;
constexpr std::uint16_t k_anar_asym_pause = 1U << 11U;

constexpr std::uint32_t k_an_wait_us = 250000U;
constexpr std::uint32_t k_an_poll_us = 10000U;

void wait_bmcr_reset_clear(std::uint8_t phy_addr) noexcept
{
    for (std::uint32_t i = 0U; i < 1000U; ++i)
    {
        std::uint16_t bmcr = 0U;
        if (hephaestus::hal::gem_phy_read(phy_addr, k_reg_bmcr, &bmcr) !=
            hephaestus::hal::error::k_ok)
        {
            return;
        }
        if ((bmcr & k_bmcr_reset) == 0U)
        {
            return;
        }
    }
}

bool an_complete_with_link(std::uint8_t phy_addr) noexcept
{
    std::uint16_t bmsr = 0U;
    if (hephaestus::hal::gem_phy_read(phy_addr, k_reg_bmsr, &bmsr) != hephaestus::hal::error::k_ok)
    {
        return false;
    }
    if (hephaestus::hal::gem_phy_read(phy_addr, k_reg_bmsr, &bmsr) != hephaestus::hal::error::k_ok)
    {
        return false;
    }
    return (bmsr & k_bmsr_link) != 0U && (bmsr & k_bmsr_an_complete) != 0U;
}

} // namespace

namespace hephaestus::hal
{

std::uint32_t gem_mac_bot()
{
    return 0x00E02A2AU;
}

std::uint32_t gem_mac_top()
{
    return 0x00001515U;
}

void gem_phy_prefer100(std::uint8_t phy_addr)
{
    std::uint16_t gbcr = 0U;
    if (gem_phy_read(phy_addr, k_reg_gbcr, &gbcr) == error::k_ok)
    {
        gbcr = static_cast<std::uint16_t>(gbcr & ~(k_gbcr_adv1000_full | k_gbcr_adv1000_half));
        if (gem_phy_write(phy_addr, k_reg_gbcr, gbcr) != error::k_ok)
        {
            return;
        }
    }

    const std::uint16_t anar = static_cast<std::uint16_t>(k_anar_selector | k_anar100_full |
                                                          k_anar_pause | k_anar_asym_pause);
    if (gem_phy_write(phy_addr, k_reg_anar, anar) != error::k_ok)
    {
        return;
    }

    std::uint16_t bmcr = 0U;
    if (gem_phy_read(phy_addr, k_reg_bmcr, &bmcr) != error::k_ok)
    {
        bmcr = 0U;
    }
    bmcr = static_cast<std::uint16_t>(bmcr | k_bmcr_an_enable | k_bmcr_an_restart | k_bmcr_duplex |
                                      k_bmcr_reset);
    if (gem_phy_write(phy_addr, k_reg_bmcr, bmcr) != error::k_ok)
    {
        return;
    }
    wait_bmcr_reset_clear(phy_addr);

    for (std::uint32_t waited = 0U; waited < k_an_wait_us; waited += k_an_poll_us)
    {
        if (an_complete_with_link(phy_addr))
        {
            break;
        }
        timer_delay_us(k_an_poll_us);
    }
}

bool gem_phy_read_speed_duplex(std::uint8_t phy_addr, std::uint16_t* speed_code, bool* full_duplex)
{
    if (speed_code == nullptr || full_duplex == nullptr)
    {
        return false;
    }
    std::uint16_t physr = 0U;
    if (gem_phy_read(phy_addr, k_reg_physr, &physr) != error::k_ok)
    {
        return false;
    }
    if ((physr & (1U << 10U)) == 0U)
    {
        return false;
    }
    *speed_code = static_cast<std::uint16_t>((physr >> 14U) & 0x3U);
    *full_duplex = (physr & (1U << 13U)) != 0U;
    return true;
}

} // namespace hephaestus::hal
