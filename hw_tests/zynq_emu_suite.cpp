// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 Emulation Validation Suite (QEMU xilinx-zynq-a9 & Renode zynq-7000).
// Exercises modeled peripherals without polling unmodeled DEVCFG PL_INIT loops.

#include "common/test_harness.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/timer.hpp"
#include "hephaestus/hal/uart.hpp"
#include "hephaestus/hal/watchdog.hpp"

#include <cstdint>

namespace
{

using namespace hephaestus;

volatile std::uint32_t g_emu_ttc_irqs = 0U;

void on_emu_ttc_irq(void* /* arg */)
{
    g_emu_ttc_irqs = g_emu_ttc_irqs + 1U;
}

void init_console() noexcept
{
    hal::rcc_enable_uart_clock(hal::uart_id::uart0);
    hal::uart_config cfg{};
    cfg.id = hal::uart_id::uart0;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

bool test_uart_console() noexcept
{
    // Verify invalid RX non-blocking check returns false cleanly without blocking.
    char ch = 0;
    const bool empty_ok = !hal::uart_try_get_char(hal::uart_id::uart0, &ch);
    return empty_ok;
}

bool test_clock_us(hw_test::suite_runner& runner) noexcept
{
    hal::clock_us_init();
    const std::uint32_t t0 = hal::clock_us();
    hal::timer_delay_us(5000U);
    const std::uint32_t t1 = hal::clock_us();
    runner.metric_u32("clock_us_delta", t1 - t0, "us");
    return t1 >= t0;
}

bool test_gpio_mio() noexcept
{
    hal::gpio_config cfg{};
    cfg.port = hal::gpio_port::A;
    cfg.pin = 0U;
    cfg.mode = hal::pin_mode::output;
    hal::gpio_init(cfg);
    hal::gpio_set(hal::gpio_port::A, 0U);
    const bool hi = hal::gpio_read(hal::gpio_port::A, 0U);
    hal::gpio_clear(hal::gpio_port::A, 0U);
    const bool lo = !hal::gpio_read(hal::gpio_port::A, 0U);
    return hi && lo;
}

bool test_ttc_timer_irq(hw_test::suite_runner& runner) noexcept
{
    g_emu_ttc_irqs = 0U;
    hal::rcc_enable_timer_clock(hal::timer_id::tim6);
    hal::timer_config cfg{};
    cfg.id = hal::timer_id::tim6;
    cfg.prescaler = 7U;
    cfg.period = 200U;
    cfg.auto_reload = true;
    hal::timer_init(cfg);
    hal::timer_start(hal::timer_id::tim6, on_emu_ttc_irq, nullptr);
    hal::timer_delay_us(15000U);
    const std::uint32_t irqs = g_emu_ttc_irqs;
    hal::timer_stop(hal::timer_id::tim6);
    runner.metric_u32("ttc_emu_irqs", irqs, "irqs");
    return irqs > 0U;
}

bool test_i2c_nack_safe() noexcept
{
    hal::i2c_config cfg{};
    cfg.id = hal::i2c_id::i2c1;
    cfg.speed = hal::i2c_speed::standard;
    hal::i2c_init(cfg);
    const std::uint8_t byte = 0xAAU;
    const hal::i2c_error err = hal::i2c_write(hal::i2c_id::i2c1, 0x77U, &byte, 1U);
    return (err == hal::i2c_error::nack) || (err == hal::i2c_error::timeout) ||
           (err == hal::i2c_error::ok);
}

bool test_swdt_safe() noexcept
{
    hal::watchdog_config cfg{};
    cfg.prescaler = hal::watchdog_prescaler::div256;
    cfg.reload_value = 4095U;
    hal::watchdog_init(cfg);
    hal::watchdog_feed();
    return true;
}

} // namespace

int main()
{
    init_console();

    hephaestus::hw_test::suite_runner runner{hephaestus::hal::uart_id::uart0, "zynq-emu"};
    runner.banner("Hephaestus Zynq-7000 Emulation Validation Suite");

    runner.record("uart0-console", test_uart_console());
    runner.record("clock-us", test_clock_us(runner));
    runner.record("gpio-mio", test_gpio_mio());
    runner.record("ttc-gic-irq", test_ttc_timer_irq(runner));
    runner.record("i2c-nack-safe", test_i2c_nack_safe());
    runner.record("swdt-safe", test_swdt_safe());

    [[maybe_unused]] const bool ok = runner.summarize();

    while (true)
    {
        __asm volatile("wfi");
    }
}
