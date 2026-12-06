// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_msc_legacy.hpp
/// @brief Optional MSC BOT/SCSI descriptor parse. Not required to use a host controller.

#include "hephaestus/hal/usb_host.hpp"

#include <cstdint>

namespace hephaestus::drivers
{

/// @brief True when @p cfg contains one MSC SCSI BOT interface with both bulk endpoints.
///        Legacy compatibility helper. Controllers do not call this for enumerate_device().
[[nodiscard]] inline bool parse_msc_descriptors(const std::uint8_t* cfg, std::uint16_t total,
                                                hal::usb_host_msc_info* info) noexcept
{
    if (cfg == nullptr || info == nullptr)
    {
        return false;
    }
    std::uint16_t i = 0U;
    bool iface_ok = false;
    info->bulk_in_ep = 0U;
    info->bulk_out_ep = 0U;
    while (i + 2U <= total)
    {
        const std::uint8_t dlen = cfg[i];
        const std::uint8_t type = cfg[i + 1U];
        if (dlen < 2U || static_cast<std::uint16_t>(i + dlen) > total)
        {
            break;
        }
        if (type == 4U && dlen >= 9U)
        {
            iface_ok = (cfg[i + 5U] == 8U && cfg[i + 6U] == 6U && cfg[i + 7U] == 0x50U);
            info->interface = cfg[i + 2U];
        }
        else if (type == 5U && dlen >= 7U && iface_ok)
        {
            const std::uint8_t ep_addr = cfg[i + 2U];
            const std::uint8_t attr = cfg[i + 3U];
            const std::uint16_t mps =
                static_cast<std::uint16_t>(cfg[i + 4U]) |
                static_cast<std::uint16_t>(static_cast<std::uint16_t>(cfg[i + 5U]) << 8U);
            if ((attr & 0x03U) == 0x02U)
            {
                if ((ep_addr & 0x80U) != 0U)
                {
                    info->bulk_in_ep = ep_addr & 0x0FU;
                    info->bulk_in_max_packet = mps;
                }
                else
                {
                    info->bulk_out_ep = ep_addr & 0x0FU;
                    info->bulk_out_max_packet = mps;
                }
            }
        }
        i = static_cast<std::uint16_t>(i + dlen);
    }
    return info->bulk_in_ep != 0U && info->bulk_out_ep != 0U;
}

} // namespace hephaestus::drivers
