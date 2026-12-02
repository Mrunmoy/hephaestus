// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F4 RTC register-level implementation.
// Reference: RM0090 Section 26 (Real-Time Clock)

#include "hephaestus/hal/rtc.hpp"

#include <cstdint>

namespace
{
// ---- Register base addresses ----
constexpr std::uint32_t k_rtc_base = 0x40002800;
constexpr std::uint32_t k_pwr_base = 0x40007000;
constexpr std::uint32_t k_rcc_base = 0x40023800;
constexpr std::uint32_t k_exti_base = 0x40013C00;

// RTC registers
volatile std::uint32_t& rtc_tr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x00);
}
volatile std::uint32_t& rtc_dr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x04);
}
volatile std::uint32_t& rtc_cr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x08);
}
volatile std::uint32_t& rtc_isr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x0C);
}
volatile std::uint32_t& rtc_prer()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x10);
}
volatile std::uint32_t& rtc_alrmar()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x1C);
}
volatile std::uint32_t& rtc_wpr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rtc_base + 0x24);
}

// PWR registers
volatile std::uint32_t& pwr_cr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_pwr_base + 0x00);
}

// RCC registers
volatile std::uint32_t& rcc_apb1_enr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rcc_base + 0x40);
}
volatile std::uint32_t& rcc_bdcr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rcc_base + 0x70);
}
volatile std::uint32_t& rcc_csr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rcc_base + 0x74);
}

// EXTI registers
volatile std::uint32_t& exti_imr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_exti_base + 0x00);
}
volatile std::uint32_t& exti_rtsr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_exti_base + 0x08);
}
volatile std::uint32_t& exti_pr()
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_exti_base + 0x14);
}

// NVIC registers
volatile std::uint32_t& nvic_iser(std::uint32_t n)
{
    return *reinterpret_cast<volatile std::uint32_t*>(0xE000E100 + 4 * n);
}
volatile std::uint32_t& nvic_icer(std::uint32_t n)
{
    return *reinterpret_cast<volatile std::uint32_t*>(0xE000E180 + 4 * n);
}

constexpr std::uint32_t k_rtc_alarm_irqn = 41;

// BCD helpers
std::uint8_t to_bcd(std::uint8_t val)
{
    return static_cast<std::uint8_t>(((val / 10) << 4) | (val % 10));
}

std::uint8_t from_bcd(std::uint8_t bcd)
{
    return static_cast<std::uint8_t>((bcd >> 4) * 10 + (bcd & 0x0F));
}

void unlock_wpr()
{
    rtc_wpr() = 0xCA;
    rtc_wpr() = 0x53;
}

void lock_wpr()
{
    rtc_wpr() = 0xFF;
}

void enter_init_mode()
{
    rtc_isr() |= (1u << 7); // INIT bit
    while ((rtc_isr() & (1u << 6)) == 0)
    {
        // Wait for INITF
    }
}

void exit_init_mode()
{
    rtc_isr() &= ~(1u << 7); // Clear INIT
}

// Alarm callback state
::hephaestus::hal::rtc_alarm_callback_fn g_alarm_callback = nullptr;
void* g_alarm_arg = nullptr;

} // namespace

namespace hephaestus
{
namespace hal
{
void rtc_init(rtc_clock_source clock_source)
{
    // 1. Enable PWR clock
    rcc_apb1_enr() |= (1u << 28);

    // 2. Enable backup domain access
    pwr_cr() |= (1u << 8); // DBP

    if (clock_source == rtc_clock_source::lsi)
    {
        // Enable LSI via RCC_CSR
        rcc_csr() |= (1u << 0); // LSION
        while ((rcc_csr() & (1u << 1)) == 0)
        {
            // Wait for LSIRDY
        }

        // Select LSI as RTC clock source (RTCSEL = 10)
        std::uint32_t bdcr = rcc_bdcr();
        bdcr &= ~(3u << 8); // Clear RTCSEL
        bdcr |= (2u << 8);  // RTCSEL = 10 (LSI)
        bdcr |= (1u << 15); // RTCEN
        rcc_bdcr() = bdcr;
    }
    else
    {
        // Enable LSE via RCC_BDCR
        rcc_bdcr() |= (1u << 0); // LSEON
        while ((rcc_bdcr() & (1u << 1)) == 0)
        {
            // Wait for LSERDY
        }

        // Select LSE as RTC clock source (RTCSEL = 01)
        std::uint32_t bdcr = rcc_bdcr();
        bdcr &= ~(3u << 8); // Clear RTCSEL
        bdcr |= (1u << 8);  // RTCSEL = 01 (LSE)
        bdcr |= (1u << 15); // RTCEN
        rcc_bdcr() = bdcr;
    }

    // Configure prescaler for 1 Hz
    unlock_wpr();
    enter_init_mode();

    if (clock_source == rtc_clock_source::lsi)
    {
        // LSI ~32 kHz: PREDIV_A=127, PREDIV_S=249 -> 32000 / (128*250) = 1 Hz
        rtc_prer() = (127u << 16) | 249u;
    }
    else
    {
        // LSE 32768 Hz: PREDIV_A=127, PREDIV_S=255 -> 32768 / (128*256) = 1 Hz
        rtc_prer() = (127u << 16) | 255u;
    }

    // 24-hour format (FMT = 0)
    rtc_cr() &= ~(1u << 6);

    exit_init_mode();
    lock_wpr();
}

void rtc_set_time(const rtc_time& time)
{
    unlock_wpr();
    enter_init_mode();

    std::uint32_t tr = 0;
    tr |= (static_cast<std::uint32_t>(to_bcd(time.hours)) << 16);
    tr |= (static_cast<std::uint32_t>(to_bcd(time.minutes)) << 8);
    tr |= (static_cast<std::uint32_t>(to_bcd(time.seconds)));
    rtc_tr() = tr;

    exit_init_mode();
    lock_wpr();
}

void rtc_get_time(rtc_time& time)
{
    // Read TR twice and compare to handle BCD shadow update
    std::uint32_t tr1 = rtc_tr();
    std::uint32_t tr2 = rtc_tr();
    if (tr1 != tr2)
    {
        tr1 = rtc_tr();
    }

    time.hours = from_bcd(static_cast<std::uint8_t>((tr1 >> 16) & 0x3F));
    time.minutes = from_bcd(static_cast<std::uint8_t>((tr1 >> 8) & 0x7F));
    time.seconds = from_bcd(static_cast<std::uint8_t>(tr1 & 0x7F));
}

void rtc_set_date(const rtc_date& date)
{
    unlock_wpr();
    enter_init_mode();

    std::uint32_t dr = 0;
    dr |= (static_cast<std::uint32_t>(to_bcd(date.year)) << 16);
    dr |= (static_cast<std::uint32_t>(date.weekday & 0x07) << 13);
    dr |= (static_cast<std::uint32_t>(to_bcd(date.month)) << 8);
    dr |= (static_cast<std::uint32_t>(to_bcd(date.day)));
    rtc_dr() = dr;

    exit_init_mode();
    lock_wpr();
}

void rtc_get_date(rtc_date& date)
{
    std::uint32_t dr1 = rtc_dr();
    std::uint32_t dr2 = rtc_dr();
    if (dr1 != dr2)
    {
        dr1 = rtc_dr();
    }

    date.year = from_bcd(static_cast<std::uint8_t>((dr1 >> 16) & 0xFF));
    date.weekday = static_cast<std::uint8_t>((dr1 >> 13) & 0x07);
    date.month = from_bcd(static_cast<std::uint8_t>((dr1 >> 8) & 0x1F));
    date.day = from_bcd(static_cast<std::uint8_t>(dr1 & 0x3F));
}

void rtc_set_alarm(const rtc_alarm_config& config, rtc_alarm_callback_fn callback, void* arg)
{
    unlock_wpr();

    // Disable Alarm A first (ALRAE in CR bit 8)
    rtc_cr() &= ~(1u << 8);

    // Wait for ALRAWF (ISR bit 0)
    while ((rtc_isr() & (1u << 0)) == 0)
    {
    }

    // Build ALRMAR register
    std::uint32_t alrm = 0;
    alrm |= static_cast<std::uint32_t>(to_bcd(config.seconds));
    alrm |= static_cast<std::uint32_t>(to_bcd(config.minutes)) << 8;
    alrm |= static_cast<std::uint32_t>(to_bcd(config.hours)) << 16;

    if (config.mask_seconds)
    {
        alrm |= (1u << 7); // MSK1
    }
    if (config.mask_minutes)
    {
        alrm |= (1u << 15); // MSK2
    }
    if (config.mask_hours)
    {
        alrm |= (1u << 23); // MSK3
    }
    if (config.mask_date)
    {
        alrm |= (1u << 31); // MSK4
    }

    rtc_alrmar() = alrm;

    // Store callback
    g_alarm_callback = callback;
    g_alarm_arg = arg;

    // Enable Alarm A interrupt (ALRAIE in CR bit 12)
    rtc_cr() |= (1u << 12);

    // Enable Alarm A (ALRAE in CR bit 8)
    rtc_cr() |= (1u << 8);

    lock_wpr();

    // Configure EXTI line 17 for RTC Alarm
    exti_imr() |= (1u << 17);
    exti_rtsr() |= (1u << 17);

    // Enable NVIC IRQ 41 (RTC Alarm)
    nvic_iser(k_rtc_alarm_irqn / 32) = (1u << (k_rtc_alarm_irqn % 32));
}

void rtc_cancel_alarm()
{
    unlock_wpr();

    // Disable Alarm A (ALRAE in CR bit 8)
    rtc_cr() &= ~(1u << 8);

    // Disable Alarm A interrupt (ALRAIE in CR bit 12)
    rtc_cr() &= ~(1u << 12);

    lock_wpr();

    // Disable NVIC IRQ 41
    nvic_icer(k_rtc_alarm_irqn / 32) = (1u << (k_rtc_alarm_irqn % 32));

    // Mask EXTI line 17
    exti_imr() &= ~(1u << 17);

    g_alarm_callback = nullptr;
    g_alarm_arg = nullptr;
}

// ── query ────────────────────────────────────────────────────
bool rtc_is_ready()
{
    // Check RSF (Register Synchronization Flag) in ISR bit 5
    return (rtc_isr() & (1u << 5)) != 0;
}

} // namespace hal
} // namespace hephaestus

extern "C" void rtc_alarm_irq_handler()
{
    // Check Alarm A flag (ALRAF in ISR bit 8)
    if (rtc_isr() & (1u << 8))
    {
        // Clear ALRAF (write 0 to bit 8, other bits preserved)
        rtc_isr() &= ~(1u << 8);

        // Clear EXTI line 17 pending
        exti_pr() = (1u << 17);

        if (g_alarm_callback != nullptr)
        {
            g_alarm_callback(g_alarm_arg);
        }
    }
}
