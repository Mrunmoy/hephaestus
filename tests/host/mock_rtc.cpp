// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock RTC implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/rtc.cpp at link time.

#include "hephaestus/hal/rtc.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void rtc_init(rtc_clock_source clock_source)
{
    ::hephaestus::test::g_rtc_init_calls.push_back({
        static_cast<std::uint8_t>(clock_source),
    });
}

void rtc_set_time(const rtc_time& time)
{
    ::hephaestus::test::g_rtc_set_time_calls.push_back({
        time.hours,
        time.minutes,
        time.seconds,
    });
    ::hephaestus::test::g_rtc_hours = time.hours;
    ::hephaestus::test::g_rtc_minutes = time.minutes;
    ::hephaestus::test::g_rtc_seconds = time.seconds;
}

void rtc_get_time(rtc_time& time)
{
    ::hephaestus::test::g_rtc_get_order.push_back('T');
    time.hours = ::hephaestus::test::g_rtc_hours;
    time.minutes = ::hephaestus::test::g_rtc_minutes;
    time.seconds = ::hephaestus::test::g_rtc_seconds;
}

void rtc_set_date(const rtc_date& date)
{
    ::hephaestus::test::g_rtc_set_date_calls.push_back({
        date.year,
        date.month,
        date.day,
        date.weekday,
    });
    ::hephaestus::test::g_rtc_year = date.year;
    ::hephaestus::test::g_rtc_month = date.month;
    ::hephaestus::test::g_rtc_day = date.day;
    ::hephaestus::test::g_rtc_weekday = date.weekday;
}

void rtc_get_date(rtc_date& date)
{
    ::hephaestus::test::g_rtc_get_order.push_back('D');
    date.year = ::hephaestus::test::g_rtc_year;
    date.month = ::hephaestus::test::g_rtc_month;
    date.day = ::hephaestus::test::g_rtc_day;
    date.weekday = ::hephaestus::test::g_rtc_weekday;
}

void rtc_set_alarm(const rtc_alarm_config& config, rtc_alarm_callback_fn callback, void* arg)
{
    ::hephaestus::test::g_rtc_alarm_calls.push_back({
        config.hours,
        config.minutes,
        config.seconds,
        config.mask_hours,
        config.mask_minutes,
        config.mask_seconds,
        config.mask_date,
        reinterpret_cast<void*>(callback),
        arg,
    });
}

void rtc_cancel_alarm()
{
    ++::hephaestus::test::g_rtc_cancel_alarm_count;
}

bool rtc_is_ready()
{
    return ::hephaestus::test::g_rtc_ready;
}

} // namespace hal
} // namespace hephaestus
