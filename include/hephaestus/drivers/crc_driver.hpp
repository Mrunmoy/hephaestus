// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file crc_driver.hpp
/// @brief Portable hardware CRC calculation unit driver (STM32F2 / STM32F4 / STM32H7).

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/core/result.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

struct stm32_crc_descriptor
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    bool has_programmable_init_poly{false};
};

extern const stm32_crc_descriptor k_stm32f207_crc_desc;
extern const stm32_crc_descriptor k_stm32f407_crc_desc;
extern const stm32_crc_descriptor k_stm32f746_crc_desc;
extern const stm32_crc_descriptor k_stm32h743_crc_desc;

/// @brief Portable STM32 CRC-32 calculation driver (RM0033 §4, RM0090 §4, RM0433 §21).
class stm32_crc_driver
{
public:
    stm32_crc_driver(const stm32_crc_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init() noexcept;
    [[nodiscard]] std::int32_t deinit() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept;

    [[nodiscard]] std::int32_t reset() noexcept;
    [[nodiscard]] core::result<std::uint32_t> accumulate(std::uint32_t word) noexcept;
    [[nodiscard]] core::result<std::uint32_t> compute(const std::uint32_t* data,
                                                      std::uint32_t word_count) noexcept;

private:
    const stm32_crc_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_initialized{false};
};

} // namespace hephaestus::drivers
