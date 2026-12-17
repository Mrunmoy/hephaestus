// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/timer.hpp"

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/timer_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_timer_driver s_timer{hephaestus::drivers::k_stm32f746_timer_desc,
                                                hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_timer_driver>);
} // namespace

namespace hephaestus::soc
{
drivers::stm32_timer_driver& timer_driver() noexcept
{
    return s_timer;
}
} // namespace hephaestus::soc

namespace hephaestus
{
namespace hal
{

void timer_init(const timer_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.init(config);
}

void timer_start(timer_id id, timer_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.start(id, callback, arg);
}

void timer_stop(timer_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.stop(id);
}

std::uint32_t timer_get_count(timer_id id)
{
    std::uint32_t count = 0U;
    [[maybe_unused]] const std::int32_t rc = s_timer.get_count(id, count);
    return count;
}

void timer_set_count(timer_id id, std::uint32_t count)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.set_count(id, count);
}

void timer_set_period(timer_id id, std::uint32_t period)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.set_period(id, period);
}

void timer_set_prescaler(timer_id id, std::uint16_t prescaler)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.set_prescaler(id, prescaler);
}

void timer_set_trgo(timer_id id, timer_trgo mode)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.set_trgo(id, mode);
}

void timer_pwm_init(const pwm_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.pwm_init(config);
}

void timer_pwm_start(timer_id id, timer_channel channel)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.pwm_start(id, channel);
}

void timer_pwm_stop(timer_id id, timer_channel channel)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.pwm_stop(id, channel);
}

void timer_pwm_set_duty(timer_id id, timer_channel channel, std::uint32_t duty)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.pwm_set_duty(id, channel, duty);
}

void timer_delay_us(std::uint32_t us)
{
    [[maybe_unused]] const std::int32_t rc = s_timer.delay_us(timer_id::tim7, us);
}

void rcc_enable_timer_clock(timer_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::rcc_gate().enable_peripheral(drivers::clock_token_timer(id));
}

void rcc_disable_timer_clock(timer_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::rcc_gate().disable_peripheral(drivers::clock_token_timer(id));
}

} // namespace hal
} // namespace hephaestus

extern "C" void tim2_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim2);
}

extern "C" void tim3_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim3);
}

extern "C" void tim4_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim4);
}

extern "C" void tim5_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim5);
}

extern "C" void tim6_dac_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim6);
}

extern "C" void tim7_irq_handler()
{
    [[maybe_unused]] const bool handled = s_timer.handle_irq(hephaestus::hal::timer_id::tim7);
}
