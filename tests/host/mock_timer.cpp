// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock Timer implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/timer.cpp at link time.

#include "hephaestus/hal/timer.hpp"
#include "mock_registers.hpp"

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace
{
bool is_valid_timer_id(timer_id id)
{
    return static_cast<std::uint8_t>(id) < k_timer_count;
}
} // namespace

void timer_init(const timer_config& config)
{
    if (!is_valid_timer_id(config.id))
    {
        return;
    }

    ::hephaestus::test::g_timer_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        config.prescaler,
        config.period,
        config.auto_reload,
        config.one_pulse,
    });
}

void timer_start(timer_id id, timer_callback_fn callback, void* arg)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    ::hephaestus::test::g_timer_start_calls.push_back({
        static_cast<std::uint8_t>(id),
        callback != nullptr,
    });
    ::hephaestus::test::g_timer_callback = reinterpret_cast<void*>(callback);
    ::hephaestus::test::g_timer_callback_arg = arg;
}

void timer_stop(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ++::hephaestus::test::g_timer_stop_count;
    ::hephaestus::test::g_timer_callback = nullptr;
    ::hephaestus::test::g_timer_callback_arg = nullptr;
}

std::uint32_t timer_get_count(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return 0;
    }
    return ::hephaestus::test::g_timer_count;
}

void timer_set_count(timer_id id, std::uint32_t count)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_set_count_val = count;
    ::hephaestus::test::g_timer_count = count;
}

void timer_set_period(timer_id id, std::uint32_t period)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_set_period_val = period;
}

void timer_set_prescaler(timer_id id, std::uint16_t prescaler)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_set_prescaler_val = prescaler;
}

void timer_set_trgo(timer_id id, timer_trgo mode)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_trgo_calls.push_back(static_cast<std::uint8_t>(mode));
}

void timer_pwm_init(const pwm_config& config)
{
    if (!is_valid_timer_id(config.id))
    {
        return;
    }

    ::hephaestus::test::g_pwm_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        static_cast<std::uint8_t>(config.channel),
        config.prescaler,
        config.period,
        config.duty,
        config.active_high,
    });
}

void timer_pwm_start(timer_id id, timer_channel channel)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    ::hephaestus::test::g_pwm_channel_actions.push_back({
        static_cast<std::uint8_t>(id),
        static_cast<std::uint8_t>(channel),
        true,
    });
}

void timer_pwm_stop(timer_id id, timer_channel channel)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    ::hephaestus::test::g_pwm_channel_actions.push_back({
        static_cast<std::uint8_t>(id),
        static_cast<std::uint8_t>(channel),
        false,
    });
}

void timer_pwm_set_duty(timer_id id, timer_channel channel, std::uint32_t duty)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    ::hephaestus::test::g_pwm_set_duty_calls.push_back({
        static_cast<std::uint8_t>(id),
        static_cast<std::uint8_t>(channel),
        duty,
    });
}

void timer_delay_us(std::uint32_t us)
{
    ::hephaestus::test::g_timer_delay_us_value = us;
}

void rcc_enable_timer_clock(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_rcc_calls.push_back({
        static_cast<std::uint8_t>(id),
        true,
    });
}

void rcc_disable_timer_clock(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    ::hephaestus::test::g_timer_rcc_calls.push_back({
        static_cast<std::uint8_t>(id),
        false,
    });
}

} // namespace hal
} // namespace hephaestus
