// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file rtc_driver.hpp
/// @brief Portable STM32 RTC driver with bounded polling, calendar validation, and ES0182/ES0392
///        shadow-read compliance.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rtc.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

struct stm32_rtc_descriptor
{
    std::uintptr_t rtc_base{0U};
    std::uintptr_t pwr_base{0U};
    std::uintptr_t rcc_base{0U};
    std::uintptr_t exti_base{0U};
    std::uint32_t pwr_enr_offset{0U};
    std::uint8_t pwr_enr_bit{0U};
    std::uint32_t rtc_apb_enr_offset{0U};
    std::uint8_t rtc_apb_enr_bit{0U};
    bool has_rtc_apb_enr{false};
    std::uint32_t exti_imr_offset{0U};
    std::uint32_t exti_rtsr_offset{0U};
    std::uint32_t exti_pr_offset{0U};
    std::uint32_t alarm_irq_id{41U};
    std::uint64_t osc_timeout_us{1000000U};
    std::uint64_t sync_timeout_us{50000U};
    std::uint32_t max_polls{1000000U};
};

extern const stm32_rtc_descriptor k_stm32f207_rtc_desc;
extern const stm32_rtc_descriptor k_stm32f407_rtc_desc;
extern const stm32_rtc_descriptor k_stm32f746_rtc_desc;
extern const stm32_rtc_descriptor k_stm32h743_rtc_desc;

/// @brief Portable STM32 real-time clock driver (RM0033 §22, RM0090 §26, RM0433 §46).
class stm32_rtc_driver
{
public:
    stm32_rtc_driver(const stm32_rtc_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(hal::rtc_clock_source source) noexcept;
    [[nodiscard]] std::int32_t deinit() noexcept;
    [[nodiscard]] bool is_ready() const noexcept;

    [[nodiscard]] std::int32_t set_time(const hal::rtc_time& time) noexcept;
    [[nodiscard]] std::int32_t get_time(hal::rtc_time& out_time) noexcept;

    [[nodiscard]] std::int32_t set_date(const hal::rtc_date& date) noexcept;
    [[nodiscard]] std::int32_t get_date(hal::rtc_date& out_date) noexcept;

    [[nodiscard]] std::int32_t set_alarm(const hal::rtc_alarm_config& config,
                                         hal::rtc_alarm_callback_fn callback, void* arg) noexcept;
    [[nodiscard]] std::int32_t cancel_alarm() noexcept;
    [[nodiscard]] bool handle_alarm_irq() noexcept;

private:
    [[nodiscard]] std::int32_t enter_init_mode() noexcept;
    void exit_init_mode() noexcept;
    [[nodiscard]] std::int32_t wait_for_synchro() noexcept;
    void unlock_write_protection() noexcept;
    void lock_write_protection() noexcept;

    const stm32_rtc_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_ready{false};
    hal::rtc_alarm_callback_fn m_alarm_callback{nullptr};
    void* m_alarm_arg{nullptr};
};

} // namespace hephaestus::drivers
