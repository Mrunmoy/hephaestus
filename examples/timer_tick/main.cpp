// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/timer.hpp"

#include <cstdint>

namespace
{
volatile std::uint32_t g_ticks = 0U;

void on_timer_tick(void* arg)
{
    volatile std::uint32_t* ticks = static_cast<volatile std::uint32_t*>(arg);
    *ticks += 1U;
}
} // namespace

int main()
{
    hephaestus::hal::rcc_enable_timer_clock(hephaestus::hal::timer_id::tim2);
    hephaestus::hal::timer_config cfg{};
    cfg.id = hephaestus::hal::timer_id::tim2;
    cfg.prescaler = 1000U;
    cfg.period = 1000U;
    hephaestus::hal::timer_init(cfg);
    hephaestus::hal::timer_set_trgo(hephaestus::hal::timer_id::tim2,
                                    hephaestus::hal::timer_trgo::update);
    hephaestus::hal::timer_start(hephaestus::hal::timer_id::tim2, &on_timer_tick,
                                 const_cast<std::uint32_t*>(&g_ticks));

    hephaestus::hal::pwm_config pwm{};
    pwm.id = hephaestus::hal::timer_id::tim3;
    pwm.channel = hephaestus::hal::timer_channel::ch1;
    pwm.prescaler = 1000U;
    pwm.period = 1000U;
    pwm.duty = 250U;
    hephaestus::hal::rcc_enable_timer_clock(hephaestus::hal::timer_id::tim3);
    hephaestus::hal::timer_pwm_init(pwm);
    hephaestus::hal::timer_pwm_start(pwm.id, pwm.channel);
    hephaestus::hal::timer_pwm_set_duty(pwm.id, pwm.channel, 500U);
    hephaestus::hal::timer_pwm_stop(pwm.id, pwm.channel);

    for (std::uint32_t spin = 0U; spin < 100000U && g_ticks == 0U; ++spin)
    {
    }
    hephaestus::hal::timer_stop(hephaestus::hal::timer_id::tim2);
    return g_ticks == 0U ? 1 : 0;
}
