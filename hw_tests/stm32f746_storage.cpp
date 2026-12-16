// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// NUCLEO-F746ZG internal flash and RTC qualification image (RAM-loaded).
//
// Persistent state touched, and how it is restored before the summary:
//   - Flash sector 7 (0x080C0000, 256 KiB, the last sector). Used only when every byte is
//     0xFF on entry; the image programs a pattern, verifies it, erases the sector and verifies
//     it blank again. Sectors 0..6 (the flash firmware) are never erased or programmed. The
//     host checks the whole flash against its pre-run dump afterwards.
//   - Backup domain (RCC_BDCR, RTC). Used only when RCC_BDCR is 0 on entry (unused); the
//     image starts LSE (X2, 32.768 kHz) and the RTC, checks time keeping, then pulses BDRST,
//     which returns the domain to its reset state.
// Option bytes are never touched.

#include "common/test_harness.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rtc.hpp"
#include "hephaestus/hal/uart.hpp"

#include <array>
#include <cstdint>

namespace
{

using namespace hephaestus;

constexpr hal::uart_id k_console = hal::uart_id::usart3;
constexpr std::uintptr_t k_sector7 = 0x080C0000U;
constexpr std::uint32_t k_sector7_bytes = 256U * 1024U;
constexpr std::uint32_t k_pattern_bytes = 4096U;
constexpr std::uintptr_t k_rcc_bdcr = 0x40023870U;
constexpr std::uintptr_t k_rcc_apb1enr = 0x40023840U;
constexpr std::uintptr_t k_pwr_cr1 = 0x40007000U;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void init_console() noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::D);
    for (std::uint8_t pin : {std::uint8_t{8U}, std::uint8_t{9U}})
    {
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::D;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::very_high;
        cfg.alternate_function = 7U;
        hal::gpio_init(cfg);
    }
    hal::rcc_enable_uart_clock(k_console);
    hal::uart_config cfg{};
    cfg.id = k_console;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

bool sector7_blank() noexcept
{
    const auto* words = reinterpret_cast<const volatile std::uint32_t*>(k_sector7);
    for (std::uint32_t i = 0U; i < k_sector7_bytes / 4U; ++i)
    {
        if (words[i] != 0xFFFFFFFFU)
        {
            return false;
        }
    }
    return true;
}

std::uint32_t pattern_word(std::uint32_t i) noexcept
{
    return (i * 0x9E3779B1U) ^ 0xF7460746U;
}

void case_flash(hw_test::suite_runner& runner) noexcept
{
    if (!sector7_blank())
    {
        runner.record_skip("flash-sector7", "sector 7 not blank on entry: NOT RUN");
        return;
    }
    runner.record("flash-sector7-blank-on-entry", true);
    bool ok = hal::flash_init() == hal::error::k_ok && hal::flash_unlock() == hal::error::k_ok;

    // Pull the lines into the D-cache first: the read after programming must not be served
    // from them (stm32_flash_v1 invalidates whole lines after programming).
    const auto* words = reinterpret_cast<const volatile std::uint32_t*>(k_sector7);
    std::uint32_t warm = 0U;
    for (std::uint32_t i = 0U; i < k_pattern_bytes / 4U; ++i)
    {
        warm ^= words[i];
    }
    runner.metric_u32("warm_xor", warm, "hex");

    static std::array<std::uint32_t, k_pattern_bytes / 4U> pattern{};
    for (std::uint32_t i = 0U; i < pattern.size(); ++i)
    {
        pattern[i] = pattern_word(i);
    }
    const std::uint32_t t0 = hal::clock_us();
    ok = ok && hal::flash_program(static_cast<std::uint32_t>(k_sector7), pattern.data(),
                                  k_pattern_bytes) == hal::error::k_ok;
    runner.metric_u32("program_4k_us", hal::clock_us() - t0, "us");
    // A 4-byte program in the middle of a line that is already cached.
    const std::uint32_t tail = 0x0746F746U;
    ok = ok && hal::flash_program(static_cast<std::uint32_t>(k_sector7 + k_pattern_bytes + 12U),
                                  &tail, 4U) == hal::error::k_ok;
    std::uint32_t mismatches = 0U;
    for (std::uint32_t i = 0U; i < pattern.size(); ++i)
    {
        mismatches += (words[i] != pattern[i]) ? 1U : 0U;
    }
    mismatches += (words[(k_pattern_bytes + 12U) / 4U] != tail) ? 1U : 0U;
    runner.metric_u32("program_mismatches", mismatches, "words");
    runner.record("flash-program-4k-verify-through-dcache", ok && mismatches == 0U);

    const std::uint32_t t1 = hal::clock_us();
    const bool erased = hal::flash_erase_sector(7U) == hal::error::k_ok;
    runner.metric_u32("erase_sector7_ms", (hal::clock_us() - t1) / 1000U, "ms");
    hal::flash_lock();
    runner.record("flash-erase-sector7-blank-again", erased && sector7_blank());
}

void case_rtc(hw_test::suite_runner& runner) noexcept
{
    const std::uint32_t bdcr = reg(k_rcc_bdcr);
    runner.metric_u32("bdcr_on_entry", bdcr, "hex");
    if (bdcr != 0U)
    {
        runner.record_skip("rtc-lse", "backup domain in use on entry: NOT RUN");
        return;
    }
    hal::rtc_init(hal::rtc_clock_source::lse);
    const bool ready = hal::rtc_is_ready();
    runner.record("rtc-lse-init", ready);
    if (ready)
    {
        hal::rtc_date date{};
        date.year = 26U;
        date.month = 12U;
        date.day = 16U;
        date.weekday = 3U;
        hal::rtc_set_date(date);
        hal::rtc_time start{};
        start.hours = 23U;
        start.minutes = 59U;
        start.seconds = 57U;
        hal::rtc_set_time(start);
        const std::uint32_t t0 = hal::clock_us();
        while ((hal::clock_us() - t0) < 4200000U)
        {
        }
        hal::rtc_time now{};
        hal::rtc_date today{};
        hal::rtc_get_time(now);
        hal::rtc_get_date(today);
        runner.metric_u32("rtc_after_4200ms_hms",
                          now.hours * 10000U + now.minutes * 100U + now.seconds, "hhmmss");
        runner.metric_u32("rtc_after_4200ms_ymd",
                          today.year * 10000U + today.month * 100U + today.day, "yymmdd");
        // 23:59:57 + 4.2 s crosses midnight: 00:00:01 on 27 December.
        runner.record("rtc-lse-timekeeping-midnight-rollover",
                      now.hours == 0U && now.minutes == 0U && now.seconds == 1U &&
                          today.day == 17U && today.month == 12U);
    }
    // Restore: BDRST returns RCC_BDCR and the RTC to their reset state (PWR_CR1.DBP set first).
    reg(k_rcc_apb1enr) |= (1U << 28U);
    reg(k_pwr_cr1) |= (1U << 8U);
    reg(k_rcc_bdcr) |= (1U << 16U);
    reg(k_rcc_bdcr) &= ~(1U << 16U);
    reg(k_pwr_cr1) &= ~(1U << 8U);
    runner.record("backup-domain-restored-to-reset", reg(k_rcc_bdcr) == 0U);
}

} // namespace

int main()
{
    hal::clock_us_init();
    init_console();
    hw_test::suite_runner runner{k_console, "stm32f746-storage"};
    runner.banner("Hephaestus STM32F746 flash and RTC qualification");
    case_flash(runner);
    case_rtc(runner);
    [[maybe_unused]] const bool all = runner.summarize();
    for (;;)
    {
        __asm volatile("wfi");
    }
}
