// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file timer_driver.hpp
/// @brief Portable timer drivers for STM32 TIM2-TIM7, Zynq-7000 TTC0/TTC1, and A9 Global Timer.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/timer.hpp"

#include <array>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 TIM2-TIM7 ──────────────────────────────────────────
struct stm32_timer_instance_desc
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    std::uint32_t irq_id{0U};
    bool is_32bit{false};
    bool has_capture_compare{false};
};

struct stm32_timer_descriptor
{
    std::array<stm32_timer_instance_desc, hal::k_timer_count> instances{};
};

extern const stm32_timer_descriptor k_stm32f207_timer_desc;
extern const stm32_timer_descriptor k_stm32f407_timer_desc;
extern const stm32_timer_descriptor k_stm32f746_timer_desc;
extern const stm32_timer_descriptor k_stm32h743_timer_desc;

/// @brief Portable STM32 TIM2-TIM7 driver (RM0033 §14-16, RM0090 §18-19, RM0433 §39/42).
class stm32_timer_driver
{
public:
    stm32_timer_driver(const stm32_timer_descriptor& desc, core::environment& env,
                       core::ownership_registry* ownership = nullptr,
                       std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::timer_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::timer_id id) noexcept;
    [[nodiscard]] std::int32_t start(hal::timer_id id, hal::timer_callback_fn callback,
                                     void* arg) noexcept;
    [[nodiscard]] std::int32_t stop(hal::timer_id id) noexcept;

    [[nodiscard]] std::int32_t get_count(hal::timer_id id, std::uint32_t& out_count) const noexcept;
    [[nodiscard]] std::int32_t set_count(hal::timer_id id, std::uint32_t count) noexcept;
    [[nodiscard]] std::int32_t set_period(hal::timer_id id, std::uint32_t period) noexcept;
    [[nodiscard]] std::int32_t set_prescaler(hal::timer_id id, std::uint16_t prescaler) noexcept;
    [[nodiscard]] std::int32_t set_trgo(hal::timer_id id, hal::timer_trgo mode) noexcept;

    [[nodiscard]] std::int32_t pwm_init(const hal::pwm_config& config) noexcept;
    [[nodiscard]] std::int32_t pwm_start(hal::timer_id id, hal::timer_channel channel) noexcept;
    [[nodiscard]] std::int32_t pwm_stop(hal::timer_id id, hal::timer_channel channel) noexcept;
    [[nodiscard]] std::int32_t pwm_set_duty(hal::timer_id id, hal::timer_channel channel,
                                            std::uint32_t duty) noexcept;

    [[nodiscard]] std::int32_t delay_us(hal::timer_id delay_timer, std::uint32_t us,
                                        std::uint32_t max_stall_polls = 10000000U) noexcept;

    [[nodiscard]] bool handle_irq(hal::timer_id id) noexcept;

private:
    struct channel_state
    {
        hal::timer_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool owns_lease{false};
        bool initialized{false};
        bool clock_on{false};
    };

    [[nodiscard]] std::int32_t acquire_timer(hal::timer_id id) noexcept;
    [[nodiscard]] std::int32_t ensure_timer_clock(std::size_t idx) noexcept;

    const stm32_timer_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<channel_state, hal::k_timer_count> m_state{};
};

// ── Zynq-7000 TTC0 / TTC1 ────────────────────────────────────
struct zynq_ttc_channel_desc
{
    std::uintptr_t block_base{0U};
    std::uint8_t channel_index{0U};
    std::uint32_t irq_id{0U};
    std::uint32_t clock_token{0U};
};

struct zynq_ttc_descriptor
{
    std::array<zynq_ttc_channel_desc, hal::k_timer_count> instances{};
};

extern const zynq_ttc_descriptor k_zynq7000_ttc_desc;

/// @brief Portable Zynq-7000 Triple Timer Counter driver (UG585 §8.5 / B.32).
class zynq_ttc_driver
{
public:
    zynq_ttc_driver(const zynq_ttc_descriptor& desc, core::environment& env,
                    core::ownership_registry* ownership = nullptr,
                    std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::timer_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::timer_id id) noexcept;
    [[nodiscard]] std::int32_t start(hal::timer_id id, hal::timer_callback_fn callback,
                                     void* arg) noexcept;
    [[nodiscard]] std::int32_t stop(hal::timer_id id) noexcept;

    [[nodiscard]] std::int32_t get_count(hal::timer_id id, std::uint32_t& out_count) const noexcept;
    [[nodiscard]] std::int32_t reset_count(hal::timer_id id) noexcept;
    [[nodiscard]] std::int32_t set_period(hal::timer_id id, std::uint32_t period) noexcept;
    [[nodiscard]] std::int32_t set_prescaler(hal::timer_id id, std::uint16_t prescaler) noexcept;

    [[nodiscard]] std::int32_t pwm_init(const hal::pwm_config& config) noexcept;
    [[nodiscard]] std::int32_t pwm_start(hal::timer_id id, hal::timer_channel channel) noexcept;
    [[nodiscard]] std::int32_t pwm_stop(hal::timer_id id, hal::timer_channel channel) noexcept;
    [[nodiscard]] std::int32_t pwm_set_duty(hal::timer_id id, hal::timer_channel channel,
                                            std::uint32_t duty) noexcept;

    [[nodiscard]] std::int32_t delay_us(hal::timer_id delay_timer, std::uint32_t us,
                                        std::uint32_t max_stall_polls = 10000000U) noexcept;

    [[nodiscard]] bool handle_irq_by_id(std::uint32_t irq_id) noexcept;
    [[nodiscard]] bool handle_irq(hal::timer_id id) noexcept;

private:
    struct channel_state
    {
        hal::timer_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool one_pulse{false};
        bool interval_mode{false};
        bool owns_lease{false};
        bool initialized{false};
    };

    [[nodiscard]] std::int32_t acquire_timer(hal::timer_id id) noexcept;

    const zynq_ttc_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<channel_state, hal::k_timer_count> m_state{};
};

// ── Zynq-7000 Cortex-A9 Global Timer ─────────────────────────
/// @brief Free-running 64-bit 1 MHz Global Timer (UG585 §8.1, A9 MPCore §4.4, EN247 AR47545).
class zynq_global_timer_driver final : public core::monotonic_clock
{
public:
    static constexpr std::uintptr_t k_default_base = 0xF8F00200U;

    explicit zynq_global_timer_driver(core::environment& env,
                                      std::uintptr_t base = k_default_base) noexcept;

    [[nodiscard]] std::int32_t init(std::uint32_t periph_clk_hz) noexcept;
    [[nodiscard]] std::int32_t deinit() noexcept;
    [[nodiscard]] bool is_ready() const noexcept;

    [[nodiscard]] std::uint64_t now_us() noexcept override;
    void delay_us(std::uint32_t us) noexcept override;
    [[nodiscard]] std::uint32_t now_us_32() noexcept;

private:
    [[nodiscard]] std::uint64_t ticks_to_us(std::uint64_t ticks) const noexcept;

    core::environment* m_env{nullptr};
    std::uintptr_t m_base{k_default_base};
    std::uint32_t m_presc_div{1U};
    std::uint32_t m_periph_clk_hz{0U};
    bool m_exact_1mhz{false};
    bool m_ready{false};
};

} // namespace hephaestus::drivers
