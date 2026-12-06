// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rtc.hpp"

#include "hephaestus/drivers/rtc_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_rtc_driver s_rtc{hephaestus::drivers::k_stm32h743_rtc_desc,
                                            hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_rtc_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void rtc_init(rtc_clock_source clock_source)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.init(clock_source);
}

void rtc_set_time(const rtc_time& time)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.set_time(time);
}

void rtc_get_time(rtc_time& time)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.get_time(time);
}

void rtc_set_date(const rtc_date& date)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.set_date(date);
}

void rtc_get_date(rtc_date& date)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.get_date(date);
}

void rtc_set_alarm(const rtc_alarm_config& config, rtc_alarm_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.set_alarm(config, callback, arg);
}

void rtc_cancel_alarm()
{
    [[maybe_unused]] const std::int32_t rc = s_rtc.cancel_alarm();
}

bool rtc_is_ready()
{
    return s_rtc.is_ready();
}

} // namespace hal
} // namespace hephaestus

extern "C" void rtc_alarm_irq_handler()
{
    [[maybe_unused]] const bool handled = s_rtc.handle_alarm_irq();
}
