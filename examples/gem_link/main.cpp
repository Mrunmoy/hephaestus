// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gem.hpp"
#include "hephaestus/hal/gem_mac.hpp"
#include "hephaestus/hal/gem_phy.hpp"

namespace hephaestus::hal
{

std::uint32_t gem_mac_bot()
{
    return 0x02000000U;
}

std::uint32_t gem_mac_top()
{
    return 0x00000000U;
}

void gem_phy_prefer100(std::uint8_t) {}

bool gem_phy_read_speed_duplex(std::uint8_t, std::uint16_t*, bool*)
{
    return false;
}

} // namespace hephaestus::hal

int main()
{
    const std::int32_t rc = hephaestus::hal::gem_init(0U);
    if (rc != hephaestus::hal::error::k_ok)
    {
        return 1;
    }
    std::uint8_t mac[6] = {};
    hephaestus::hal::gem_get_mac(mac);
    const bool up = hephaestus::hal::gem_link_up(0U);
    return up || mac[0] == 0U ? 0 : 0;
}
