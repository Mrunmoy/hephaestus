// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file stm32_suite_common.hpp
/// @brief Shared header-only bare-metal validation suite for STM32F207, STM32F407, and STM32H743.

#include "common/test_harness.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/crc.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rng.hpp"
#include "hephaestus/hal/rtc.hpp"
#include "hephaestus/hal/timer.hpp"
#include "hephaestus/hal/uart.hpp"
#include "hephaestus/hal/usb.hpp"

#include <cstdint>

namespace hephaestus::hw_test
{

inline volatile std::uint32_t g_stm32_tim2_irqs = 0U;

inline void on_stm32_tim2_irq(void* /* arg */) noexcept
{
    g_stm32_tim2_irqs = g_stm32_tim2_irqs + 1U;
}

inline void init_stm32_usart1_console() noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::A);

    hal::gpio_config tx{};
    tx.port = hal::gpio_port::A;
    tx.pin = 9U;
    tx.mode = hal::pin_mode::alternate_function;
    tx.speed = hal::output_speed::very_high;
    tx.alternate_function = 7U;
    hal::gpio_init(tx);

    hal::gpio_config rx{};
    rx.port = hal::gpio_port::A;
    rx.pin = 10U;
    rx.mode = hal::pin_mode::alternate_function;
    rx.speed = hal::output_speed::very_high;
    rx.alternate_function = 7U;
    hal::gpio_init(rx);

    hal::rcc_enable_uart_clock(hal::uart_id::usart1);
    hal::uart_config cfg{};
    cfg.id = hal::uart_id::usart1;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

inline int run_stm32_suite(const char* suite_name, bool expect_h7_dual_bank,
                           bool expect_i2c_unimplemented) noexcept
{
    init_stm32_usart1_console();

    suite_runner runner{hal::uart_id::usart1, suite_name};
    runner.banner("Hephaestus STM32 Validation & Soak Suite");

    // 1. USART1 non-blocking RX check + clock_us init
    {
        char ch = 0;
        const bool rx_empty = !hal::uart_try_get_char(hal::uart_id::usart1, &ch);
        runner.record("usart1-console", rx_empty);
    }

    // 2. CRC-32/MPEG-2 golden vectors (RM0033/RM0090/RM0433)
    {
        hal::rcc_enable_crc_clock();
        const bool init_ok = (hal::crc_init() == hal::error::k_ok);
        static constexpr std::uint32_t k_v0[1]{0x00000000U};
        static constexpr std::uint32_t k_v1[1]{0x00000001U};
        static constexpr std::uint32_t k_v2[1]{0x12345678U};
        static constexpr std::uint32_t k_v3[3]{0x00000001U, 0x00000002U, 0x00000003U};
        const std::uint32_t c0 = hal::crc_compute(k_v0, 1U);
        const std::uint32_t c1 = hal::crc_compute(k_v1, 1U);
        const std::uint32_t c2 = hal::crc_compute(k_v2, 1U);
        const std::uint32_t c3 = hal::crc_compute(k_v3, 3U);
        const bool crc_ok = init_ok && (c0 == 0xC704DD7BU) && (c1 == 0xC3C5C0CCU) &&
                            (c2 == 0xDF8A8A2BU) && (c3 == 0x64C51784U);
        hal::crc_deinit();
        runner.record("crc-mpeg2-golden", crc_ok);
    }

    // 3. GPIO Port D output set/clear/toggle readback
    {
        hal::rcc_enable_gpio_clock(hal::gpio_port::D);
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::D;
        cfg.pin = 12U;
        cfg.mode = hal::pin_mode::output;
        hal::gpio_init(cfg);
        hal::gpio_set(hal::gpio_port::D, 12U);
        const bool hi = hal::gpio_read(hal::gpio_port::D, 12U);
        hal::gpio_clear(hal::gpio_port::D, 12U);
        const bool lo = !hal::gpio_read(hal::gpio_port::D, 12U);
        hal::gpio_toggle(hal::gpio_port::D, 12U);
        const bool tog = hal::gpio_read(hal::gpio_port::D, 12U);
        hal::gpio_clear(hal::gpio_port::D, 12U);
        runner.record("gpio-bsrr-readback", hi && lo && tog);
    }

    // 4. Timer & clock_us monotonicity
    {
        hal::clock_us_init();
        const std::uint32_t t0 = hal::clock_us();
        hal::timer_delay_us(2000U);
        const std::uint32_t t1 = hal::clock_us();
        hal::rcc_enable_timer_clock(hal::timer_id::tim2);
        hal::timer_config cfg{};
        cfg.id = hal::timer_id::tim2;
        cfg.prescaler = 0U;
        cfg.period = 0xFFFFU;
        cfg.auto_reload = true;
        hal::timer_init(cfg);
        hal::timer_start(hal::timer_id::tim2, nullptr, nullptr);
        for (std::uint32_t spin = 0U; spin < 2000U; ++spin)
        {
            __asm volatile("nop");
        }
        const std::uint32_t cnt = hal::timer_get_count(hal::timer_id::tim2);
        hal::timer_stop(hal::timer_id::tim2);
        runner.metric_u32("clock_us_2ms_delta", t1 - t0, "us");
        runner.metric_u32("tim2_sample_count", cnt, "ticks");
        runner.record("timer-clockus", (t1 >= t0) && (cnt > 0U));
    }

    // 5. TIM2 NVIC IRQ delivery validation (bounded by clock_us and spin guard)
    {
        g_stm32_tim2_irqs = 0U;
        hal::rcc_enable_timer_clock(hal::timer_id::tim2);
        hal::timer_config cfg{};
        cfg.id = hal::timer_id::tim2;
        cfg.prescaler = 49U;
        cfg.period = 200U;
        cfg.auto_reload = true;
        hal::timer_init(cfg);
        hal::timer_start(hal::timer_id::tim2, on_stm32_tim2_irq, nullptr);
        const std::uint32_t t0 = hal::clock_us();
        for (std::uint32_t spin = 0U; (spin < 500000U) && (g_stm32_tim2_irqs < 5U); ++spin)
        {
            if ((hal::clock_us() - t0) > 25000U)
            {
                break;
            }
            __asm volatile("nop");
        }
        const std::uint32_t irqs = g_stm32_tim2_irqs;
        hal::timer_stop(hal::timer_id::tim2);
        runner.metric_u32("tim2_nvic_irqs", irqs, "irqs");
        runner.record("tim2-nvic-irq", irqs > 0U);
    }

    // 6. Flash read-only geometry & dual-bank contract (non-destructive)
    {
        const std::int32_t init_rc = hal::flash_init();
        const std::uint32_t count = hal::flash_sector_count();
        const hal::flash_sector sec0 = hal::flash_sector_info(0U);
        std::uint32_t boot_bank = 0U;
        const std::int32_t bank_rc = hal::flash_get_boot_bank(&boot_bank);
        const bool bank_ok = expect_h7_dual_bank ? (bank_rc == hal::error::k_ok &&
                                                    (boot_bank == 1U || boot_bank == 2U))
                                                 : (bank_rc == hal::error::k_no_sys);
        hal::flash_lock();
        runner.metric_u32("flash_sectors", count, "sectors");
        runner.record("flash-ro-contract", (init_rc == hal::error::k_ok) && (count > 0U) &&
                                               (sec0.address == 0x08000000U) && bank_ok);
    }

    // 7. I2C contract. A stub platform expects every call to be invalid.
    //    An implemented platform rejects a null buffer and accepts a zero-length probe.
    {
        hal::i2c_config cfg{};
        cfg.id = hal::i2c_id::i2c1;
        cfg.speed = hal::i2c_speed::standard;
        hal::i2c_init(cfg);
        std::uint8_t dummy = 0U;
        const hal::i2c_error rc_null = hal::i2c_write(hal::i2c_id::i2c1, 0x50U, nullptr, 1U);
        const hal::i2c_error rc_probe = hal::i2c_read(hal::i2c_id::i2c1, 0x50U, &dummy, 0U);
        const bool i2c_ok =
            expect_i2c_unimplemented
                ? (rc_null == hal::i2c_error::invalid &&
                   hal::i2c_write(hal::i2c_id::i2c1, 0x50U, &dummy, 1U) == hal::i2c_error::invalid)
                : (rc_null == hal::i2c_error::invalid && rc_probe == hal::i2c_error::ok);
        runner.record("i2c-error-contract", i2c_ok);
    }

    // 8. RNG probe (may be non-functional on QEMU/unclocked simulators; reports cleanly)
    {
        hal::rcc_enable_rng_clock();
        if (hal::rng_init() == hal::error::k_ok)
        {
            std::uint32_t r0 = 0U;
            std::uint32_t r1 = 0U;
            const bool rng_ok =
                (hal::rng_read(r0) == hal::error::k_ok) && (hal::rng_read(r1) == hal::error::k_ok);
            hal::rng_deinit();
            runner.metric_u32("rng_sample", r0, "u32");
            runner.record("rng-read", rng_ok);
        }
        else
        {
            runner.record_skip("rng-read", "rng_init unavailable in target env");
        }
    }

    [[maybe_unused]] const bool ok = runner.summarize();

    while (true)
    {
        __asm volatile("wfi");
    }
}

} // namespace hephaestus::hw_test
