// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file bdma_driver.hpp
/// @brief STM32H7 BDMA + DMAMUX2 (RM0433 §16.6, Table 128). Not a DMA1/2 stream.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief RCC token for BDMA. Instance 3 is outside hal::dma_controller and MDMA.
inline constexpr std::uint32_t k_h7_bdma_clock_token = make_clock_token(clock_domain_id::dma, 3U);

/// @brief DMAMUX2 request ids (RM0433 Table 128).
inline constexpr std::uint8_t k_bdma_req_spi6_rx = 11U;
inline constexpr std::uint8_t k_bdma_req_spi6_tx = 12U;
inline constexpr std::uint8_t k_bdma_req_i2c4_rx = 13U;
inline constexpr std::uint8_t k_bdma_req_i2c4_tx = 14U;
/// RM0433 Table 128. DMAMUX2 adc3_dma. Circular 16-bit acquisition uses DMA2
/// request 115; this id is not programmed by the 8-bit one-shot arm().
inline constexpr std::uint8_t k_bdma_req_adc3 = 17U;

/// @brief Independent BDMA controller. Channels are not DMA1/2 streams.
class stm32h7_bdma
{
public:
    static constexpr std::uintptr_t k_base = 0x58025400U;
    static constexpr std::uintptr_t k_dmamux2_base = 0x58025800U;
    static constexpr std::uint32_t k_channel_count = 8U;

    explicit stm32h7_bdma(core::environment& env) noexcept
        : m_env(&env)
    {
    }

    /// Memory-to-memory copy. Request 0, MEM2MEM, both addresses increment.
    [[nodiscard]] std::int32_t copy_m2m(std::uint8_t channel, std::uintptr_t src,
                                        std::uintptr_t dst, std::uint16_t bytes,
                                        std::uint32_t timeout_loops) noexcept;

    /// Arm a peripheral transfer. Does not wait. DIR follows to_periph.
    [[nodiscard]] std::int32_t arm(std::uint8_t channel, std::uint8_t request,
                                   std::uintptr_t periph, std::uintptr_t mem, std::uint16_t count,
                                   bool to_periph, bool memory_increment) noexcept;

    [[nodiscard]] std::int32_t wait(std::uint8_t channel, std::uint32_t timeout_loops) noexcept;
    /// @brief k_ok releases the buffer. k_device_owned means the channel is still live.
    [[nodiscard]] std::int32_t stop(std::uint8_t channel) noexcept;

private:
    struct channel_window
    {
        std::uintptr_t addr{0U};
        std::uint16_t bytes{0U};
        bool invalidate_on_done{false};
    };

    [[nodiscard]] std::int32_t enable_clock() noexcept;
    [[nodiscard]] std::int32_t disable_channel(std::uint8_t channel) noexcept;
    void release_window(std::uint8_t channel) noexcept;

    core::environment* m_env{nullptr};
    std::array<channel_window, k_channel_count> m_window{};
    std::array<bool, k_channel_count> m_channel_held{};
};

} // namespace hephaestus::drivers
