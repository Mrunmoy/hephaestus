// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file watchdog_driver.hpp
/// @brief Portable watchdog drivers for STM32 IWDG and Zynq-7000 SWDT.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/watchdog.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 IWDG ───────────────────────────────────────────────
struct stm32_iwdg_descriptor
{
    std::uintptr_t base{0U};
    std::uint64_t sync_timeout_us{50000U};
    std::uint32_t max_polls{1000000U};
};

extern const stm32_iwdg_descriptor k_stm32f207_iwdg_desc;
extern const stm32_iwdg_descriptor k_stm32f407_iwdg_desc;
extern const stm32_iwdg_descriptor k_stm32f746_iwdg_desc;
extern const stm32_iwdg_descriptor k_stm32h743_iwdg_desc;

/// @brief Portable STM32 Independent Watchdog driver with bounded PVU/RVU synchronization
///        (RM0033 §19, RM0090 §21, RM0433 §45).
class stm32_iwdg_driver
{
public:
    stm32_iwdg_driver(const stm32_iwdg_descriptor& desc, core::environment& env,
                      core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                      std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::watchdog_config& config) noexcept;
    [[nodiscard]] std::int32_t feed() noexcept;
    [[nodiscard]] std::int32_t release() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept;

private:
    const stm32_iwdg_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_initialized{false};
};

// ── Zynq-7000 SWDT ───────────────────────────────────────────
struct zynq_swdt_descriptor
{
    std::uintptr_t base{0xF8005000U};
    std::uintptr_t slcr_base{0xF8000000U};
    std::uint32_t clock_token{0U};
};

extern const zynq_swdt_descriptor k_zynq7000_swdt_desc;

/// @brief Portable Zynq-7000 System Watchdog Timer driver (UG585 §8.4 / B.31).
class zynq_swdt_driver
{
public:
    zynq_swdt_driver(const zynq_swdt_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::watchdog_config& config, bool enable_reset = true,
                                    bool enable_irq = false) noexcept;
    [[nodiscard]] std::int32_t feed() noexcept;
    [[nodiscard]] std::int32_t stop() noexcept;
    [[nodiscard]] bool is_expired() const noexcept;
    [[nodiscard]] bool is_initialized() const noexcept;

private:
    const zynq_swdt_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_initialized{false};
};

} // namespace hephaestus::drivers
