// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file timer.hpp
/// @brief General-purpose timers and PWM.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Timer instance.
// ── types ────────────────────────────────────────────────────
enum class timer_id : std::uint8_t
{
    tim2 = 0,
    tim3,
    tim4,
    tim5,
    tim6,
    tim7
};

/// @brief Timer count.
constexpr std::uint32_t k_timer_count = 6;

/// @brief Timer channel.
enum class timer_channel : std::uint8_t
{
    ch1 = 0,
    ch2,
    ch3,
    ch4
};

/// @brief Timer callback fn.
using timer_callback_fn = void (*)(void* arg);

/// @brief TIMx_CR2 MMS master mode selection (RM0090 §18.3.3).
enum class timer_trgo : std::uint8_t
{
    reset = 0,  // 000
    enable = 1, // 001
    update = 2, // 010 — pulse on update event
};

/// @brief Timer configuration.
struct timer_config
{
    timer_id id;
    /// @brief Divides timer clock by (prescaler + 1).
    std::uint16_t prescaler = 0;
    /// @brief Auto-reload value (ARR).
    std::uint32_t period = 0;
    /// @brief ARPE: buffer ARR writes.
    bool auto_reload = true;
    /// @brief OPM: stop after one update event.
    bool one_pulse = false;
};

/// @brief PWM output configuration.
struct pwm_config
{
    timer_id id;
    timer_channel channel;
    std::uint16_t prescaler = 0;
    /// @brief ARR: determines PWM frequency.
    std::uint32_t period = 0;
    /// @brief CCRx: determines duty cycle.
    std::uint32_t duty = 0;
    /// @brief Output polarity.
    bool active_high = true;
};

/// @brief Basic timer: init, start with periodic interrupt, stop.
/// @param config Peripheral configuration.
// ── counting ─────────────────────────────────────────────────
void timer_init(const timer_config& config);
/// @brief Start timer.
/// @param id Peripheral instance.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
void timer_start(timer_id id, timer_callback_fn callback, void* arg);
/// @brief Stop timer.
/// @param id Peripheral instance.
void timer_stop(timer_id id);

/// @brief Counter access.
/// @param id Peripheral instance.
/// @return The timer counter value.
[[nodiscard]] std::uint32_t timer_get_count(timer_id id);
/// @brief Set the timer counter.
/// @param id Peripheral instance.
/// @param count Number of blocks or transfers.
void timer_set_count(timer_id id, std::uint32_t count);

/// @brief Period/prescaler update (takes effect at next update event if ARPE=1).
/// @param id Peripheral instance.
/// @param period Period count.
void timer_set_period(timer_id id, std::uint32_t period);
/// @brief Set the timer prescaler.
/// @param id Peripheral instance.
/// @param prescaler Clock prescaler.
void timer_set_prescaler(timer_id id, std::uint16_t prescaler);

/// @brief Configure TRGO master mode (TIMx_CR2.MMS). RM0090 §18.3.3.
/// @param id Peripheral instance.
/// @param mode Master mode selection.
void timer_set_trgo(timer_id id, timer_trgo mode);

/// @brief PWM output.
/// @param config Peripheral configuration.
// ── pwm ──────────────────────────────────────────────────────
void timer_pwm_init(const pwm_config& config);
/// @brief Start timer pwm.
/// @param id Peripheral instance.
/// @param channel Channel index.
void timer_pwm_start(timer_id id, timer_channel channel);
/// @brief Stop timer pwm.
/// @param id Peripheral instance.
/// @param channel Channel index.
void timer_pwm_stop(timer_id id, timer_channel channel);
/// @brief Set the PWM duty cycle.
/// @param id Peripheral instance.
/// @param channel Channel index.
/// @param duty Duty cycle.
void timer_pwm_set_duty(timer_id id, timer_channel channel, std::uint32_t duty);

/// @brief Microsecond delay (blocking, uses TIM7).
/// @param us Delay in microseconds.
// ── delay ────────────────────────────────────────────────────
void timer_delay_us(std::uint32_t us);

/// @brief RCC clock enable/disable.
/// @param id Peripheral instance.
// ── clock ────────────────────────────────────────────────────
void rcc_enable_timer_clock(timer_id id);
/// @brief Disable the timer clock.
/// @param id Peripheral instance.
void rcc_disable_timer_clock(timer_id id);

} // namespace hal
} // namespace hephaestus
