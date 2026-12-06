// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file rtc.hpp
/// @brief Real-time clock time, date, and alarm.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief RTC clock source.
// ── types ────────────────────────────────────────────────────
enum class rtc_clock_source : std::uint8_t
{
    // Internal ~32 kHz RC oscillator
    // Internal ~32 kHz RC oscillator
    lsi = 0, // Internal ~32 kHz RC oscillator
    lse,     // External 32.768 kHz crystal
};

/// @brief Time of day.
struct rtc_time
{
    /// @brief 0-23.
    std::uint8_t hours = 0;
    /// @brief 0-59.
    std::uint8_t minutes = 0;
    /// @brief 0-59.
    std::uint8_t seconds = 0;
};

/// @brief Calendar date.
struct rtc_date
{
    /// @brief 0-99 (offset from 2000).
    std::uint8_t year = 0;
    /// @brief 1-12.
    std::uint8_t month = 1;
    /// @brief 1-31.
    std::uint8_t day = 1;
    /// @brief 1-7 (1=Monday).
    std::uint8_t weekday = 1;
};

/// @brief Alarm configuration.
struct rtc_alarm_config
{
    std::uint8_t hours = 0;
    std::uint8_t minutes = 0;
    std::uint8_t seconds = 0;
    /// @brief true = ignore hours.
    bool mask_hours = true;
    /// @brief true = ignore minutes.
    bool mask_minutes = true;
    /// @brief false = match seconds.
    bool mask_seconds = false;
    /// @brief true = ignore date.
    bool mask_date = true;
};

/// @brief Rtc alarm callback fn.
using rtc_alarm_callback_fn = void (*)(void* arg);

/// @brief Initialize rtc.
/// @param clock_source RTC clock source.
// ── time ─────────────────────────────────────────────────────
void rtc_init(rtc_clock_source clock_source);
/// @brief Set the time of day.
/// @param time Time of day.
void rtc_set_time(const rtc_time& time);
/// @brief Read the time of day.
/// @param time Time of day.
void rtc_get_time(rtc_time& time);
/// @brief Set the calendar date.
/// @param date Calendar date.
void rtc_set_date(const rtc_date& date);
/// @brief Read the calendar date.
/// @param date Calendar date.
void rtc_get_date(rtc_date& date);
/// @brief Arm the alarm.
/// @param config Peripheral configuration.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
// ── alarm ────────────────────────────────────────────────────
void rtc_set_alarm(const rtc_alarm_config& config, rtc_alarm_callback_fn callback, void* arg);
/// @brief Disarm the alarm.
void rtc_cancel_alarm();
/// @brief Report whether the RTC has been initialized.
/// @return True when it is ready.
// ── query ────────────────────────────────────────────────────
[[nodiscard]] bool rtc_is_ready();

} // namespace hal
} // namespace hephaestus
