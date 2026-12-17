// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file hephaestus_frame_driver.hpp
/// @brief charon::pal::frame_driver implemented on top of hephaestus::drivers::stm32_eth.
///
/// Header-only, no allocation, no exceptions. The adapter owns no hardware: the application
/// brings the MAC up, starts it, reads the PHY, and tells the adapter the link state it saw
/// (set_link_up). Charon then moves frames through send_frame/recv_frame, which copy through the
/// driver's own arena. Checksum offload stays off, so Charon computes every checksum itself.

#include "charon/core/error.hpp"
#include "charon/core/result.hpp"
#include "charon/pal/frame_driver.hpp"
#include "hephaestus/drivers/eth_driver.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace charon_consumer
{

/// @brief Counters kept by the adapter (independent of the driver's own stm32_eth_stats).
struct frame_driver_stats
{
    std::uint32_t tx_frames{0U};      ///< send_frame calls that the driver accepted.
    std::uint32_t tx_retries{0U};     ///< k_again results retried inside one send_frame.
    std::uint32_t tx_would_block{0U}; ///< send_frame calls that ran out of retries.
    std::uint32_t tx_link_down{0U};   ///< send_frame calls rejected because the link was down.
    std::uint32_t tx_io_errors{0U};   ///< k_invalid / k_io / k_no_sys mapped to io_error.
    std::uint32_t rx_frames{0U};      ///< Frames handed to Charon.
    std::uint32_t rx_too_large{0U};   ///< k_no_mem: frame larger than Charon's buffer.
    std::uint32_t rx_io_errors{0U};   ///< Any other non-k_again recv result.
    std::uint32_t max_rx_frame{0U};   ///< Largest frame handed to Charon, bytes.
    std::uint32_t max_tx_frame{0U};   ///< Largest frame transmitted, bytes.
};

/// @brief Charon layer-2 driver over a started hephaestus::drivers::stm32_eth.
class hephaestus_frame_driver final : public charon::pal::frame_driver
{
public:
    /// Each k_again retry re-enters stm32_eth::send, which reclaims completed TX descriptors.
    /// At 100 Mbit/s one full-size frame leaves the wire in about 123 us; this bound covers
    /// several frames of ring drain before the adapter reports would_block.
    static constexpr std::uint32_t k_default_tx_retries = 20000U;

    /// @param eth Driver that the application has initialised and will start.
    /// @param tx_retries How many k_again results one send_frame absorbs before would_block.
    explicit hephaestus_frame_driver(hephaestus::drivers::stm32_eth& eth,
                                     std::uint32_t tx_retries = k_default_tx_retries) noexcept
        : m_eth(eth)
        , m_tx_retries(tx_retries)
    {
    }

    hephaestus_frame_driver(const hephaestus_frame_driver&) = delete;
    hephaestus_frame_driver& operator=(const hephaestus_frame_driver&) = delete;
    hephaestus_frame_driver(hephaestus_frame_driver&&) = delete;
    hephaestus_frame_driver& operator=(hephaestus_frame_driver&&) = delete;

    // ── Charon frame_driver contract ───────────────────────────

    [[nodiscard]] charon::core::error
    send_frame(const std::span<const std::uint8_t> frame) noexcept override
    {
        if (!m_link_up)
        {
            ++m_stats.tx_link_down;
            return charon::core::error::link_down;
        }
        std::int32_t rc = hephaestus::hal::error::k_again;
        for (std::uint32_t attempt = 0U; attempt <= m_tx_retries; ++attempt)
        {
            rc = m_eth.send(frame.data(), frame.size());
            if (rc != hephaestus::hal::error::k_again) [[likely]]
            {
                break;
            }
            ++m_stats.tx_retries;
        }
        if (rc == hephaestus::hal::error::k_ok) [[likely]]
        {
            ++m_stats.tx_frames;
            const auto len = static_cast<std::uint32_t>(frame.size());
            m_stats.max_tx_frame = (len > m_stats.max_tx_frame) ? len : m_stats.max_tx_frame;
            return charon::core::error::ok;
        }
        if (rc == hephaestus::hal::error::k_again)
        {
            ++m_stats.tx_would_block;
            return charon::core::error::would_block;
        }
        ++m_stats.tx_io_errors;
        return charon::core::error::io_error;
    }

    [[nodiscard]] charon::core::result<std::size_t>
    recv_frame(const std::span<std::uint8_t> dst) noexcept override
    {
        std::size_t len = 0U;
        const std::int32_t rc = m_eth.recv(dst.data(), dst.size(), len);
        if (rc == hephaestus::hal::error::k_ok) [[likely]]
        {
            ++m_stats.rx_frames;
            const auto len32 = static_cast<std::uint32_t>(len);
            m_stats.max_rx_frame = (len32 > m_stats.max_rx_frame) ? len32 : m_stats.max_rx_frame;
            return len;
        }
        if (rc == hephaestus::hal::error::k_again)
        {
            return charon::core::error::would_block;
        }
        if (rc == hephaestus::hal::error::k_no_mem)
        {
            // The driver already dropped the frame and returned its descriptor to the DMA.
            ++m_stats.rx_too_large;
            return charon::core::error::invalid_length;
        }
        ++m_stats.rx_io_errors;
        return charon::core::error::io_error;
    }

    [[nodiscard]] bool link_up() const noexcept override
    {
        return m_link_up;
    }

    [[nodiscard]] std::array<std::uint8_t, 6> mac_address() const noexcept override
    {
        return m_eth.mac_address();
    }

    [[nodiscard]] std::uint16_t mtu() const noexcept override
    {
        return 1500U;
    }

    [[nodiscard]] offload_caps capabilities() const noexcept override
    {
        // Driver is initialised with rx_checksum_offload = tx_checksum_insertion = false.
        return offload_caps{};
    }

    // ── Application side ───────────────────────────────────────

    /// @brief Record the PHY link state the application last read over MDIO.
    void set_link_up(bool up) noexcept
    {
        m_link_up = up;
    }

    [[nodiscard]] const frame_driver_stats& stats() const noexcept
    {
        return m_stats;
    }

private:
    hephaestus::drivers::stm32_eth& m_eth;
    std::uint32_t m_tx_retries;
    bool m_link_up{false};
    frame_driver_stats m_stats{};
};

} // namespace charon_consumer
