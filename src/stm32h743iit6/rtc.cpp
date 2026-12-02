// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 RTC stub (no RTC peripheral on PS).

#include "hephaestus/hal/rtc.hpp"

namespace hephaestus
{
namespace hal
{
// ── time ─────────────────────────────────────────────────────
void rtc_init(rtc_clock_source) {}
void rtc_set_time(const rtc_time&) {}
void rtc_get_time(rtc_time& time)
{
    time.hours = 0;
    time.minutes = 0;
    time.seconds = 0;
}
void rtc_set_date(const rtc_date&) {}
void rtc_get_date(rtc_date& date)
{
    date.year = 0;
    date.month = 1;
    date.day = 1;
    date.weekday = 1;
}
// ── alarm ────────────────────────────────────────────────────
void rtc_set_alarm(const rtc_alarm_config&, rtc_alarm_callback_fn, void*) {}
void rtc_cancel_alarm() {}
// ── query ────────────────────────────────────────────────────
bool rtc_is_ready()
{
    return false;
}
} // namespace hal
} // namespace hephaestus
