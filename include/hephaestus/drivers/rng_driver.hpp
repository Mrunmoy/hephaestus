// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file rng_driver.hpp
/// @brief Portable hardware TRNG driver with TRM error recovery (STM32F2 / STM32F4 / STM32H7).

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

struct stm32_rng_descriptor
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    std::uint64_t timeout_us{50000U};
    std::uint32_t max_polls{1000000U};
    std::uint8_t max_seed_recoveries{3U};
};

extern const stm32_rng_descriptor k_stm32f207_rng_desc;
extern const stm32_rng_descriptor k_stm32f407_rng_desc;
extern const stm32_rng_descriptor k_stm32f746_rng_desc;
extern const stm32_rng_descriptor k_stm32h743_rng_desc;

struct rng_diagnostics
{
    std::uint32_t samples_read{0U};
    std::uint32_t seed_recoveries{0U};
    std::uint32_t clock_errors{0U};
    std::uint32_t timeouts{0U};
    std::uint32_t zero_word_retries{0U};
};

/// @brief Portable STM32 TRNG driver implementing RM0090 §24.3.2 & RM0433 §34.3.7 error recovery.
class stm32_rng_driver
{
public:
    stm32_rng_driver(const stm32_rng_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init() noexcept;
    [[nodiscard]] std::int32_t deinit() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept;

    [[nodiscard]] std::int32_t read(std::uint32_t& out_value) noexcept;
    [[nodiscard]] std::int32_t read_words(std::uint32_t* out_words, std::size_t count) noexcept;
    [[nodiscard]] const rng_diagnostics& diagnostics() const noexcept;

private:
    [[nodiscard]] std::int32_t recover_seed_error() noexcept;

    const stm32_rng_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_initialized{false};
    rng_diagnostics m_stats{};
};

} // namespace hephaestus::drivers
