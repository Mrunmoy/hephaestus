// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file mdma_driver.hpp
/// @brief STM32H7 MDMA as its own controller (RM0433 §14.5). Not a DMA1/2 stream.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief RCC token for MDMA. Instance 2 is outside hal::dma_controller (dma1/dma2).
inline constexpr std::uint32_t k_h7_mdma_clock_token = make_clock_token(clock_domain_id::dma, 2U);

/// @brief One software-triggered memory-to-memory block. Linked lists are not offered.
class stm32h7_mdma
{
public:
    static constexpr std::uintptr_t k_base = 0x52000000U;
    static constexpr std::uint32_t k_channel_count = 16U;

    explicit stm32h7_mdma(core::environment& env) noexcept
        : m_env(&env)
    {
    }

    [[nodiscard]] std::int32_t copy(std::uint8_t channel, std::uintptr_t src, std::uintptr_t dst,
                                    std::uint32_t bytes, std::uint32_t timeout_loops) noexcept;
    /// @brief k_ok means EN was observed clear and the caller may reuse the buffer.
    [[nodiscard]] std::int32_t release(std::uint8_t channel) noexcept;

private:
    [[nodiscard]] std::int32_t quiesce(std::uint32_t channel_off) noexcept;

    core::environment* m_env{nullptr};
    std::array<bool, k_channel_count> m_channel_held{};
};

} // namespace hephaestus::drivers
