// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// NUCLEO-F746ZG watchdog reset images (RAM-loaded), run under host supervision by
// tools/run_stm32f746_reset.py. HEPH_WDG_MODE selects the watchdog:
//   1 = IWDG (hal::watchdog_* over the shared IWDG driver, LSI-clocked),
//   2 = WWDG (drivers::stm32_wwdg_driver, PCLK1-clocked, window and early wake-up).
//
// Sequence: clear the RCC_CSR reset flags (RMVF; volatile state, not persistent), arm the
// watchdog, show that refreshing keeps the MCU alive, then stop refreshing and print
// WDG_STOP_FEEDING. The watchdog reset then boots whatever firmware is in flash. The host sees
// that boot on the VCP and reads RCC_CSR over SWD: exactly this watchdog's flag must be set.
// If the reset never comes, the host resets the target itself after a bounded wait.

#include "common/test_harness.hpp"
#include "hephaestus/drivers/wwdg_driver.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/uart.hpp"
#include "hephaestus/hal/watchdog.hpp"
#include "stm32f746zgt6/soc_env.hpp"

#include <cstdint>

#ifndef HEPH_WDG_MODE
#define HEPH_WDG_MODE 1
#endif

namespace
{

using namespace hephaestus;
namespace drv = hephaestus::drivers;

constexpr hal::uart_id k_console = hal::uart_id::usart3;
constexpr std::uintptr_t k_rcc_csr = 0x40023874U;
constexpr std::uint32_t k_csr_rmvf = 1U << 24U;
constexpr std::uint32_t k_csr_iwdgrstf = 1U << 29U;
constexpr std::uint32_t k_csr_wwdgrstf = 1U << 30U;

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

void wait_us(std::uint32_t us) noexcept
{
    const std::uint32_t t0 = hal::clock_us();
    while ((hal::clock_us() - t0) < us)
    {
    }
}

void stop_feeding(hw_test::suite_runner& runner, void (*before_stop)() = nullptr) noexcept
{
    [[maybe_unused]] const bool ok = runner.summarize();
    if (before_stop != nullptr)
    {
        before_stop();
    }
    hw_test::write_str(k_console, "WDG_STOP_FEEDING\r\n");
    for (;;)
    {
    }
}

#if HEPH_WDG_MODE == 2
drv::stm32_wwdg_driver* g_wwdg = nullptr;
volatile std::uint32_t g_ewi_count = 0U;
volatile bool g_ewi_refresh = true;

void on_ewi(void* /*arg*/) noexcept
{
    g_ewi_count = g_ewi_count + 1U;
    if (g_ewi_refresh && g_wwdg != nullptr)
    {
        [[maybe_unused]] const std::int32_t rc = g_wwdg->refresh();
    }
}
#endif

} // namespace

#if HEPH_WDG_MODE == 2
extern "C" void wwdg_irq_handler()
{
    if (g_wwdg != nullptr)
    {
        [[maybe_unused]] const bool handled = g_wwdg->handle_irq();
    }
}
#endif

int main()
{
    hal::clock_us_init();
    init_console();
    hw_test::suite_runner runner{k_console,
                                 HEPH_WDG_MODE == 2 ? "stm32f746-wwdg" : "stm32f746-iwdg"};
    runner.banner("Hephaestus STM32F746 watchdog reset qualification");
    runner.metric_u32("csr_before_clear", reg(k_rcc_csr), "hex");
    reg(k_rcc_csr) |= k_csr_rmvf;
    const std::uint32_t csr = reg(k_rcc_csr);
    runner.record("rcc-csr-flags-cleared", (csr & (k_csr_iwdgrstf | k_csr_wwdgrstf)) == 0U);

#if HEPH_WDG_MODE == 1
    // LSI (~32 kHz) / 32 = ~1 kHz; reload 200 -> ~200 ms (LSI tolerance: 17..47 kHz).
    hal::watchdog_config cfg{};
    cfg.prescaler = hal::watchdog_prescaler::div32;
    cfg.reload_value = 200U;
    hal::watchdog_init(cfg);
    // Refresh every 50 ms for 1.5 s: far longer than the timeout, so a missing refresh would
    // have reset the MCU before the next line is printed.
    for (std::uint32_t i = 0U; i < 30U; ++i)
    {
        wait_us(50000U);
        hal::watchdog_feed();
    }
    runner.record("iwdg-refresh-keeps-alive-1500ms", true);
    stop_feeding(runner);
#else
    drv::stm32_wwdg_driver wwdg{drv::k_stm32f746_wwdg_desc, soc::env()};
    g_wwdg = &wwdg;
    drv::wwdg_config cfg{};
    // 20 ms timeout with a 5 ms closed window after every refresh.
    std::int32_t rc = drv::stm32_wwdg_driver::compute_config(g_apb1_clock, 20000U, 5000U, cfg);
    runner.metric_u32("wwdg_timeout_us", cfg.timeout_us, "us");
    runner.metric_u32("wwdg_window_us", cfg.window_us, "us");
    runner.metric_u32("wwdg_tick_us", cfg.tick_us, "us");
    rc = (rc == hal::error::k_ok) ? wwdg.set_early_wakeup_callback(on_ewi, nullptr) : rc;
    rc = (rc == hal::error::k_ok) ? wwdg.start(cfg) : rc;
    runner.record("wwdg-start", rc == hal::error::k_ok);
    if (rc != hal::error::k_ok)
    {
        [[maybe_unused]] const bool s = runner.summarize();
        for (;;)
        {
        }
    }
    // Inside the closed window the driver must refuse (a write there would reset the MCU).
    const std::int32_t early = wwdg.refresh();
    runner.record("wwdg-refresh-refused-in-closed-window", early == hal::error::k_again);
    // Refresh inside the open window for 500 ms.
    std::uint32_t refreshes = 0U;
    const std::uint32_t t0 = hal::clock_us();
    while ((hal::clock_us() - t0) < 500000U)
    {
        if (wwdg.refresh() == hal::error::k_ok)
        {
            ++refreshes;
        }
    }
    runner.metric_u32("wwdg_open_window_refreshes", refreshes, "count");
    runner.record("wwdg-open-window-refresh-500ms", refreshes > 0U);
    // Early wake-up: the callback refreshes at T = 0x40 for 300 ms.
    rc = wwdg.enable_early_wakeup();
    wait_us(300000U);
    runner.metric_u32("wwdg_ewi_count", g_ewi_count, "count");
    // One EWI per counter period; accept half the nominal count to absorb rounding.
    runner.record("wwdg-early-wakeup-refresh-300ms",
                  rc == hal::error::k_ok && g_ewi_count >= (300000U / cfg.timeout_us) / 2U);
    runner.record("wwdg-deinit-refused-once-started", wwdg.deinit() == hal::error::k_perm);
    stop_feeding(runner, [] { g_ewi_refresh = false; });
#endif
}
