// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/timer.hpp"

#include "hephaestus/drivers/timer_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::zynq_ttc_driver s_ttc{hephaestus::drivers::k_zynq7000_ttc_desc,
                                           hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_ttc_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void timer_init(const timer_config& config)
{
    timer_config clamped = config;
    if (clamped.period > 0xFFFFU)
    {
        clamped.period = 0xFFFFU;
    }
    [[maybe_unused]] const std::int32_t rc = s_ttc.init(clamped);
}

void timer_start(timer_id id, timer_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.start(id, callback, arg);
}

void timer_stop(timer_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.stop(id);
}

std::uint32_t timer_get_count(timer_id id)
{
    std::uint32_t count = 0U;
    [[maybe_unused]] const std::int32_t rc = s_ttc.get_count(id, count);
    return count;
}

void timer_set_count(timer_id id, std::uint32_t /* count */)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.reset_count(id);
}

void timer_set_period(timer_id id, std::uint32_t period)
{
    const std::uint32_t clamped = (period > 0xFFFFU) ? 0xFFFFU : period;
    [[maybe_unused]] const std::int32_t rc = s_ttc.set_period(id, clamped);
}

void timer_set_prescaler(timer_id id, std::uint16_t prescaler)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.set_prescaler(id, prescaler);
}

void timer_set_trgo(timer_id /* id */, timer_trgo /* mode */) {}

void timer_pwm_init(const pwm_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.pwm_init(config);
}

void timer_pwm_start(timer_id id, timer_channel channel)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.pwm_start(id, channel);
}

void timer_pwm_stop(timer_id id, timer_channel channel)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.pwm_stop(id, channel);
}

void timer_pwm_set_duty(timer_id id, timer_channel channel, std::uint32_t duty)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.pwm_set_duty(id, channel, duty);
}

void timer_delay_us(std::uint32_t us)
{
    [[maybe_unused]] const std::int32_t rc = s_ttc.delay_us(timer_id::tim7, us);
}

void rcc_enable_timer_clock(timer_id /* id */) {}

void rcc_disable_timer_clock(timer_id /* id */) {}

} // namespace hal
} // namespace hephaestus

extern "C" void ttc_irq_handler(std::uint32_t irq_id)
{
    [[maybe_unused]] const bool handled = s_ttc.handle_irq_by_id(irq_id);
}
