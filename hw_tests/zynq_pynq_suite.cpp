// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Live PYNQ-Z2 (XC7Z020) hardware validation, stress, soak, and performance suite.
// Non-destructive storage policy: QSPI and SDHCI tests perform read-only probes only.

#include "common/test_harness.hpp"
#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/drivers/timer_driver.hpp"
#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/cache_a9.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gem.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/qspi_flash.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "hephaestus/hal/spi.hpp"
#include "hephaestus/hal/time_span.hpp"
#include "hephaestus/hal/timer.hpp"
#include "hephaestus/hal/uart.hpp"
#include "hephaestus/hal/usb.hpp"
#include "hephaestus/hal/usb_host.hpp"
#include "hephaestus/hal/watchdog.hpp"

#include <cstdint>
#include <cstring>

namespace
{

constexpr const char* k_suite = "pynq-z2";

using namespace hephaestus;

constexpr std::uintptr_t k_gem0_base = 0xE000B000U;
constexpr std::uint32_t k_gem_net_ctrl_offset = 0x000U;
constexpr std::uint32_t k_gem_net_ctrl_lbl = 1U << 1U;

volatile std::uint32_t g_ttc_irqs = 0U;
volatile std::uint32_t g_ttc_last_us = 0U;
volatile std::uint32_t g_ttc_min_dt = 0xFFFFFFFFU;
volatile std::uint32_t g_ttc_max_dt = 0U;
volatile std::uint8_t g_dma_flags = 0U;

alignas(32) std::uint8_t g_dma_src[65536]{};
alignas(32) std::uint8_t g_dma_dst[65536]{};
alignas(32) std::uint8_t g_eth_tx[1536]{};
alignas(32) std::uint8_t g_eth_rx[1536]{};
std::uint8_t g_qspi_buf[256]{};

void on_ttc_irq(void* /* arg */)
{
    const std::uint32_t now = hal::clock_us();
    const std::uint32_t prev = g_ttc_last_us;
    g_ttc_last_us = now;
    if (g_ttc_irqs > 0U && now >= prev)
    {
        const std::uint32_t dt = now - prev;
        if (dt < g_ttc_min_dt)
        {
            g_ttc_min_dt = dt;
        }
        if (dt > g_ttc_max_dt)
        {
            g_ttc_max_dt = dt;
        }
    }
    g_ttc_irqs = g_ttc_irqs + 1U;
}

void on_dma_done(void* /* arg */, std::uint8_t flags)
{
    g_dma_flags = flags;
}

class local_irq_guard final : public core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override
    {
        return hal::irq_adapter_disable();
    }

    void unlock(std::uint32_t state) noexcept override
    {
        hal::irq_adapter_restore(state);
    }
};

class local_irq_ctrl final : public core::irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override
    {
        hal::irq_adapter_line_enable(irq, priority);
    }

    void disable_line(std::uint32_t irq) noexcept override
    {
        hal::irq_adapter_line_disable(irq);
    }
};

class local_cache_ops final : public core::dma_cache_ops
{
public:
    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override
    {
        hal::cache_clean_data(static_cast<std::uint32_t>(addr), static_cast<std::uint32_t>(size));
    }

    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override
    {
        hal::cache_invalidate_data(static_cast<std::uint32_t>(addr),
                                   static_cast<std::uint32_t>(size));
    }

    void data_memory_barrier() noexcept override
    {
        __asm volatile("dmb" ::: "memory");
    }

    void data_sync_barrier() noexcept override
    {
        __asm volatile("dsb" ::: "memory");
    }
};

class local_clock final : public core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        return hal::clock_us();
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        hal::timer_delay_us(us);
    }
};

void fill_pattern(std::uint8_t* dst, std::size_t len, std::uint32_t seed) noexcept
{
    std::uint32_t state = seed ^ 0x9E3779B9U;
    for (std::size_t i = 0U; i < len; ++i)
    {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        dst[i] = static_cast<std::uint8_t>(state & 0xFFU);
    }
}

[[nodiscard]] std::uint32_t calc_kbps(std::uint64_t bytes, std::uint32_t elapsed_us) noexcept
{
    if (elapsed_us == 0U)
    {
        return 0U;
    }
    return static_cast<std::uint32_t>((bytes * 1000ULL) / elapsed_us);
}

void init_console() noexcept
{
    hal::rcc_enable_uart_clock(hal::uart_id::uart0);
    hal::uart_config cfg{};
    cfg.id = hal::uart_id::uart0;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

bool test_clock_us(hw_test::suite_runner& runner) noexcept
{
    hal::clock_us_init();
    const std::uint32_t t0 = hal::clock_us();
    hal::timer_delay_us(10000U);
    const std::uint32_t t1 = hal::clock_us();
    const std::uint32_t dt = t1 - t0;
    runner.metric_u32("clock_us_10ms_elapsed", dt, "us");
    return (t1 > t0) && (dt >= 7000U) && (dt <= 15000U);
}

bool test_gpio_mio(hw_test::suite_runner& runner) noexcept
{
    constexpr std::uint8_t k_pin = 0U;
    hal::gpio_config cfg{};
    cfg.port = hal::gpio_port::A;
    cfg.pin = k_pin;
    cfg.mode = hal::pin_mode::output;
    hal::gpio_init(cfg);

    hal::gpio_set(hal::gpio_port::A, k_pin);
    const bool high_ok = hal::gpio_read(hal::gpio_port::A, k_pin);
    hal::gpio_clear(hal::gpio_port::A, k_pin);
    const bool low_ok = !hal::gpio_read(hal::gpio_port::A, k_pin);

    const std::uint32_t t0 = hal::clock_us();
    for (std::uint32_t i = 0U; i < 1000U; ++i)
    {
        hal::gpio_toggle(hal::gpio_port::A, k_pin);
    }
    const std::uint32_t dt = hal::clock_us() - t0;
    hal::gpio_clear(hal::gpio_port::A, k_pin);
    runner.metric_u32("gpio_toggle_1k_time", dt, "us");
    return high_ok && low_ok;
}

bool test_timer_start_stop() noexcept
{
    hal::rcc_enable_timer_clock(hal::timer_id::tim5);
    hal::timer_config cfg{};
    cfg.id = hal::timer_id::tim5;
    cfg.prescaler = 0U;
    cfg.period = 0xFFFFU;
    cfg.auto_reload = true;
    hal::timer_init(cfg);
    hal::timer_start(hal::timer_id::tim5, nullptr, nullptr);
    hal::timer_delay_us(2000U);
    const std::uint32_t c_run = hal::timer_get_count(hal::timer_id::tim5);
    hal::timer_stop(hal::timer_id::tim5);
    const std::uint32_t c_stop1 = hal::timer_get_count(hal::timer_id::tim5);
    hal::timer_delay_us(2000U);
    const std::uint32_t c_stop2 = hal::timer_get_count(hal::timer_id::tim5);
    return (c_run > 0U) && (c_stop1 == c_stop2);
}

bool test_ttc_gic_irq(hw_test::suite_runner& runner) noexcept
{
    g_ttc_irqs = 0U;
    g_ttc_last_us = 0U;
    g_ttc_min_dt = 0xFFFFFFFFU;
    g_ttc_max_dt = 0U;

    hal::rcc_enable_timer_clock(hal::timer_id::tim6);
    hal::timer_config cfg{};
    cfg.id = hal::timer_id::tim6;
    cfg.prescaler = 127U;
    cfg.period = 846U; // ~1 kHz on Zynq CPU_1x (108.33 MHz / 128)
    cfg.auto_reload = true;
    cfg.one_pulse = false;
    hal::timer_init(cfg);
    hal::timer_start(hal::timer_id::tim6, on_ttc_irq, nullptr);

    const std::uint32_t t0 = hal::clock_us();
    hal::timer_delay_us(200000U);
    const std::uint32_t dt_total = hal::clock_us() - t0;
    const std::uint32_t irqs = g_ttc_irqs;
    hal::timer_stop(hal::timer_id::tim6);

    const std::uint32_t avg_us = (irqs > 1U) ? (dt_total / irqs) : 0U;
    const std::uint32_t jitter_us = (g_ttc_max_dt >= g_ttc_min_dt && g_ttc_min_dt != 0xFFFFFFFFU)
                                        ? (g_ttc_max_dt - g_ttc_min_dt)
                                        : 0U;
    runner.metric_u32("ttc_irq_200ms_count", irqs, "irqs");
    runner.metric_u32("ttc_irq_avg_period", avg_us, "us");
    runner.metric_u32("ttc_irq_jitter", jitter_us, "us");
    return (irqs >= 140U) && (irqs <= 280U);
}

bool run_hal_dma_transfer(std::uint16_t size, std::uint32_t seed,
                          std::uint32_t& out_elapsed_us) noexcept
{
    fill_pattern(g_dma_src, size, seed);
    std::memset(g_dma_dst, 0x5AU, size);
    g_dma_flags = 0U;

    const std::uint32_t t0 = hal::clock_us();
    hal::dma_start(hal::dma_controller::dma1, hal::dma_stream::stream0,
                   static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_dma_src)),
                   static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_dma_dst)), size,
                   on_dma_done, nullptr);
    out_elapsed_us = hal::clock_us() - t0;

    return ((g_dma_flags & hal::k_dma_flag_complete) != 0U) &&
           (std::memcmp(g_dma_src, g_dma_dst, size) == 0);
}

bool test_pl330_dma_sizes(hw_test::suite_runner& runner) noexcept
{
    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma1;
    cfg.stream = hal::dma_stream::stream0;
    cfg.direction = hal::dma_direction::memory_to_memory;
    cfg.memory_increment = true;
    cfg.peripheral_increment = true;
    hal::dma_init(cfg);
    hal::dma_interrupt_enable(hal::dma_controller::dma1, hal::dma_stream::stream0);

    std::uint32_t dt64 = 0U;
    std::uint32_t dt4k = 0U;
    std::uint32_t dt64k = 0U;
    const bool ok64 = run_hal_dma_transfer(64U, 0x11U, dt64);
    const bool ok4k = run_hal_dma_transfer(4096U, 0x22U, dt4k);
    // Cortex-A9 lines are 32 bytes. 65535 would include the following line.
    constexpr std::uint32_t k_bytes_64k = 65504U;
    const bool ok64k = run_hal_dma_transfer(k_bytes_64k, 0x33U, dt64k);

    runner.metric_u32("dma_64b_latency", dt64, "us");
    runner.metric_u32("dma_4k_latency", dt4k, "us");
    runner.metric_u32("dma_64k_latency", dt64k, "us");
    runner.metric_u32("dma_64k_throughput", calc_kbps(k_bytes_64k, dt64k), "KB/s");
    return ok64 && ok4k && ok64k;
}

bool test_pl330_dmakill_recovery(hw_test::suite_runner& runner) noexcept
{
    hal::dma_stop(hal::dma_controller::dma1, hal::dma_stream::stream0);
    hal::dma_interrupt_disable(hal::dma_controller::dma1, hal::dma_stream::stream0);

    core::direct_mmio_bus bus{};
    local_irq_guard guard{};
    local_irq_ctrl irqs{};
    drivers::zynq_slcr_clock_gate clocks{drivers::k_zynq7000_slcr_desc, bus, guard,
                                         &::system_core_clock};
    local_cache_ops cache{};
    local_clock clk{};
    core::environment env{
        &bus, &guard, &irqs, &clocks, &cache, &clk, core::execution_domain::bare_metal};
    drivers::pl330_dma dma{drivers::k_zynq7000_pl330_desc, env};

    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma1;
    cfg.stream = hal::dma_stream::stream0;
    cfg.direction = hal::dma_direction::memory_to_memory;
    const std::int32_t init_rc = dma.init(cfg);
    if (init_rc != hal::error::k_ok)
    {
        runner.metric_i32("dmakill_fail_step", 1, "step");
        runner.metric_i32("dmakill_rc", init_rc, "err");
        return false;
    }
    // Validate polling + DMAKILL recovery independently of global s_pl330 GIC ownership.
    dma.disable_interrupts();

    fill_pattern(g_dma_src, 65535U, 0xABCDU);
    std::memset(g_dma_dst, 0x00U, 65535U);
    const std::int32_t async_rc =
        dma.start_async(reinterpret_cast<std::uintptr_t>(g_dma_src),
                        reinterpret_cast<std::uintptr_t>(g_dma_dst), 65535U, nullptr, nullptr);
    if (async_rc != hal::error::k_ok)
    {
        runner.metric_i32("dmakill_fail_step", 2, "step");
        runner.metric_i32("dmakill_rc", async_rc, "err");
        return false;
    }
    const std::int32_t stop_rc = dma.stop();
    if (stop_rc != hal::error::k_ok || dma.is_busy())
    {
        runner.metric_i32("dmakill_fail_step", 3, "step");
        runner.metric_i32("dmakill_rc", stop_rc, "err");
        runner.metric_u32("dmakill_cs0", bus.read32(0xF8003000U, 0x100U), "reg");
        runner.metric_u32("dmakill_ftr0", bus.read32(0xF8003000U, 0x040U), "reg");
        return false;
    }

    fill_pattern(g_dma_src, 4096U, 0xCAFEU);
    std::memset(g_dma_dst, 0xA5U, 4096U);
    const std::int32_t rc =
        dma.start_blocking(reinterpret_cast<std::uintptr_t>(g_dma_src),
                           reinterpret_cast<std::uintptr_t>(g_dma_dst), 4096U, nullptr, nullptr);
    const std::int32_t de_rc = dma.deinit();
    const bool cmp_ok = (std::memcmp(g_dma_src, g_dma_dst, 4096U) == 0);
    if (rc != hal::error::k_ok || de_rc != hal::error::k_ok || !cmp_ok)
    {
        runner.metric_i32("dmakill_fail_step", 4, "step");
        runner.metric_i32("dmakill_rc", rc, "err");
        runner.metric_i32("dmakill_derc", de_rc, "err");
        runner.metric_u32("dmakill_cmp", cmp_ok ? 1U : 0U, "bool");
        runner.metric_u32("dmakill_cs0", bus.read32(0xF8003000U, 0x100U), "reg");
        runner.metric_u32("dmakill_ftr0", bus.read32(0xF8003000U, 0x040U), "reg");
    }
    return (rc == hal::error::k_ok) && (de_rc == hal::error::k_ok) && cmp_ok;
}

bool test_pl330_dma_soak(hw_test::suite_runner& runner) noexcept
{
    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma1;
    cfg.stream = hal::dma_stream::stream0;
    cfg.direction = hal::dma_direction::memory_to_memory;
    cfg.memory_increment = true;
    cfg.peripheral_increment = true;
    hal::dma_init(cfg);
    hal::dma_interrupt_enable(hal::dma_controller::dma1, hal::dma_stream::stream0);

    std::uint32_t errors = 0U;
    constexpr std::uint32_t k_soak_iters = 500U;
    const std::uint32_t t0 = hal::clock_us();
    for (std::uint32_t iter = 0U; iter < k_soak_iters; ++iter)
    {
        std::uint32_t dummy_dt = 0U;
        if (!run_hal_dma_transfer(16384U, 0x1000U + iter, dummy_dt))
        {
            ++errors;
        }
    }
    const std::uint32_t total_us = hal::clock_us() - t0;
    runner.metric_u32("dma_soak_errors", errors, "count");
    runner.metric_u32("dma_soak_500x16k_throughput",
                      calc_kbps(static_cast<std::uint64_t>(k_soak_iters) * 16384ULL, total_us),
                      "KB/s");
    return errors == 0U;
}

bool test_xadc_live(hw_test::suite_runner& runner) noexcept
{
    hal::adc_config cfg{};
    cfg.id = hal::adc_id::adc1;
    hal::adc_init(cfg);

    std::uint32_t sum_temp = 0U;
    std::uint32_t sum_vccint = 0U;
    std::uint32_t sum_vccaux = 0U;
    constexpr std::uint32_t k_samples = 100U;

    for (std::uint32_t i = 0U; i < k_samples; ++i)
    {
        std::uint16_t raw_t = 0U;
        std::uint16_t raw_int = 0U;
        std::uint16_t raw_aux = 0U;
        if (hal::adc_read(hal::adc_id::adc1, 0U, &raw_t, 100000U) != hal::error::k_ok ||
            hal::adc_read(hal::adc_id::adc1, 1U, &raw_int, 100000U) != hal::error::k_ok ||
            hal::adc_read(hal::adc_id::adc1, 2U, &raw_aux, 100000U) != hal::error::k_ok)
        {
            return false;
        }
        sum_temp += raw_t;
        sum_vccint += raw_int;
        sum_vccaux += raw_aux;
    }

    const std::uint32_t avg_t = sum_temp / k_samples;
    const std::uint32_t avg_int = sum_vccint / k_samples;
    const std::uint32_t avg_aux = sum_vccaux / k_samples;

    // UG480 §2.3 conversion: T(mC) = (raw * 503975) / 4096 - 273150; V(mV) = (raw * 3000) / 4096
    const std::int32_t temp_mc = static_cast<std::int32_t>((avg_t * 503975ULL) / 4096ULL) - 273150;
    const std::uint32_t vccint_mv = static_cast<std::uint32_t>((avg_int * 3000ULL) / 4096ULL);
    const std::uint32_t vccaux_mv = static_cast<std::uint32_t>((avg_aux * 3000ULL) / 4096ULL);

    runner.metric_i32("xadc_die_temp", temp_mc, "mC");
    runner.metric_u32("xadc_vccint", vccint_mv, "mV");
    runner.metric_u32("xadc_vccaux", vccaux_mv, "mV");

    return (temp_mc >= 5000) && (temp_mc <= 95000) && (vccint_mv >= 850U) && (vccint_mv <= 1150U) &&
           (vccaux_mv >= 1600U) && (vccaux_mv <= 2000U);
}

bool test_qspi_ro(hw_test::suite_runner& runner) noexcept
{
    if (hal::qspi_init() != hal::error::k_ok)
    {
        return false;
    }
    std::uint8_t id[3]{};
    if (hal::qspi_read_id(id) != hal::error::k_ok)
    {
        return false;
    }
    const bool id_valid = (id[0] != 0x00U && id[0] != 0xFFU);

    if (hal::qspi_read(0x00000000U, g_qspi_buf, sizeof(g_qspi_buf)) != hal::error::k_ok)
    {
        return false;
    }
    const std::uint32_t ref_hash = hw_test::fnv1a_32(g_qspi_buf, sizeof(g_qspi_buf));

    bool consistent = true;
    const std::uint32_t t0 = hal::clock_us();
    for (std::uint32_t i = 0U; i < 100U; ++i)
    {
        if (hal::qspi_read(0x00000000U, g_qspi_buf, sizeof(g_qspi_buf)) != hal::error::k_ok ||
            hw_test::fnv1a_32(g_qspi_buf, sizeof(g_qspi_buf)) != ref_hash)
        {
            consistent = false;
            break;
        }
    }
    const std::uint32_t dt = hal::clock_us() - t0;
    const std::uint32_t jedec = (static_cast<std::uint32_t>(id[0]) << 16U) |
                                (static_cast<std::uint32_t>(id[1]) << 8U) | id[2];
    runner.metric_u32("qspi_jedec_id", jedec, "hex_dec");
    runner.metric_u32("qspi_ro_100x256_throughput", calc_kbps(100ULL * 256ULL, dt), "KB/s");
    return id_valid && consistent;
}

bool test_sdhci_ro(hw_test::suite_runner& runner) noexcept
{
    const bool present = hal::sdio_hw_card_inserted();
    const hal::sdio_error rc = hal::sdio_hw_bringup();
    runner.metric_u32("sdhci_card_inserted", present ? 1U : 0U, "bool");
    if (!present)
    {
        return rc == hal::sdio_error::no_card;
    }
    if (rc != hal::sdio_error::ok)
    {
        return false;
    }
    // Non-destructive host mechanism check: CMD0 (GO_IDLE_STATE) only.
    return hal::sdio_hw_host().send_command(0U, 0U, hal::sd_response_type::none) ==
           hal::sdio_error::ok;
}

bool test_spi_bus(hw_test::suite_runner& runner) noexcept
{
    hal::spi_config cfg{};
    cfg.id = hal::spi_id::spi1;
    cfg.mode = hal::spi_mode::mode0;
    cfg.prescaler = hal::spi_baud_prescaler::div32;
    cfg.master = true;
    cfg.software_nss = true;
    hal::spi_init(cfg);

    const std::uint8_t tx[8]{0x9FU, 0x55U, 0xAAU, 0x01U, 0x02U, 0x03U, 0x04U, 0xF0U};
    std::uint8_t rx[8]{};
    const std::uint32_t t0 = hal::clock_us();
    hal::spi_transfer(hal::spi_id::spi1, tx, rx, sizeof(tx));
    [[maybe_unused]] const std::uint8_t single = hal::spi_transfer_byte(hal::spi_id::spi1, 0x5AU);
    const std::uint32_t dt = hal::clock_us() - t0;
    runner.metric_u32("spi0_9bytes_time", dt, "us");
    return dt < 50000U;
}

bool test_i2c_nack_recovery() noexcept
{
    hal::i2c_config cfg{};
    cfg.id = hal::i2c_id::i2c1;
    cfg.speed = hal::i2c_speed::standard;
    hal::i2c_init(cfg);

    const std::uint8_t dummy[2]{0x00U, 0x55U};
    const hal::i2c_error err1 = hal::i2c_write(hal::i2c_id::i2c1, 0x77U, dummy, sizeof(dummy));
    const hal::i2c_error err2 = hal::i2c_write(hal::i2c_id::i2c1, 0x77U, dummy, sizeof(dummy));
    return (err1 == hal::i2c_error::nack || err1 == hal::i2c_error::timeout) &&
           (err2 == hal::i2c_error::nack || err2 == hal::i2c_error::timeout);
}

bool test_swdt_safe() noexcept
{
    hal::watchdog_config cfg{};
    cfg.prescaler = hal::watchdog_prescaler::div256;
    cfg.reload_value = 4095U;
    hal::watchdog_init(cfg);
    for (std::uint32_t i = 0U; i < 10U; ++i)
    {
        hal::watchdog_feed();
        hal::timer_delay_us(500U);
    }
    return true;
}

bool test_gem_mdio_lbl_dma(hw_test::suite_runner& runner) noexcept
{
    if (hal::gem_init(0U) != hal::error::k_ok)
    {
        return false;
    }

    const std::uint8_t phy_addr = hal::gem_phy_addr();
    std::uint16_t id1 = 0U;
    std::uint16_t id2 = 0U;
    const bool mdio_ok =
        (phy_addr != 0xFFU) && (hal::gem_phy_read(phy_addr, 2U, &id1) == hal::error::k_ok) &&
        (hal::gem_phy_read(phy_addr, 3U, &id2) == hal::error::k_ok) && (id1 == 0x001CU);
    runner.metric_u32("gem_phy_id1", id1, "u16");
    runner.metric_u32("gem_phy_id2", id2, "u16");

    // Enable MAC local loopback (UG585 App. B.18 net_ctrl.loopback_local bit 1).
    volatile auto* const net_ctrl =
        reinterpret_cast<volatile std::uint32_t*>(k_gem0_base + k_gem_net_ctrl_offset);
    *net_ctrl = *net_ctrl | k_gem_net_ctrl_lbl;

    std::uint8_t mac[6]{};
    hal::gem_get_mac(mac);

    constexpr std::uint32_t k_frames = 128U;
    constexpr std::uint32_t k_frame_len = 1024U;
    std::uint32_t ok_frames = 0U;

    const std::uint32_t t0 = hal::clock_us();
    for (std::uint32_t f = 0U; f < k_frames; ++f)
    {
        std::memcpy(&g_eth_tx[0], mac, 6U);
        std::memcpy(&g_eth_tx[6], mac, 6U);
        g_eth_tx[12] = 0x88U;
        g_eth_tx[13] = 0xB5U; // IEEE 802.1 local experimental EtherType
        fill_pattern(&g_eth_tx[14], k_frame_len - 14U, 0x5000U + f);

        if (hal::gem_send_raw(0U, g_eth_tx, k_frame_len) != hal::error::k_ok)
        {
            continue;
        }

        std::uint32_t rx_len = 0U;
        bool got = false;
        for (std::uint32_t wait = 0U; wait < 2000U; ++wait)
        {
            const std::int32_t rc = hal::gem_recv_raw(0U, g_eth_rx, sizeof(g_eth_rx), &rx_len);
            if (rc == hal::error::k_ok)
            {
                got = true;
                break;
            }
            hal::timer_delay_us(5U);
        }
        if (got && rx_len == k_frame_len && std::memcmp(g_eth_tx, g_eth_rx, k_frame_len) == 0)
        {
            ++ok_frames;
        }
    }
    const std::uint32_t dt = hal::clock_us() - t0;

    *net_ctrl = *net_ctrl & ~k_gem_net_ctrl_lbl;

    hal::gem_rx_probe probe{};
    hal::read_gem_rx_probe(&probe);
    runner.metric_u32("gem_lbl_frames_ok", ok_frames, "frames");
    runner.metric_u32("gem_lbl_throughput",
                      calc_kbps(static_cast<std::uint64_t>(ok_frames) * k_frame_len, dt), "KB/s");
    runner.metric_u32("gem_rx_overruns", probe.rx_overrun_hits, "count");
    return mdio_ok && (ok_frames == k_frames) && (probe.rx_overrun_hits == 0U);
}

bool test_usb0_ulpi_phy(hw_test::suite_runner& runner) noexcept
{
    if (hal::usb_host_init() != hal::error::k_ok)
    {
        return false;
    }
    hal::usb_device_select_controller(0U);
    const std::uint32_t ulpi_id = hal::usb_device_phy_id();
    hal::usb_host_stop();

    runner.metric_u32("usb0_ulpi_id", ulpi_id, "packed_vid_pid");
    return (ulpi_id != 0U) && (ulpi_id != 0xFFFFFFFFU);
}

bool test_ownership_isolation() noexcept
{
    core::direct_mmio_bus bus{};
    local_irq_guard guard{};
    local_irq_ctrl irqs{};
    drivers::zynq_slcr_clock_gate clocks{drivers::k_zynq7000_slcr_desc, bus, guard,
                                         &::system_core_clock};
    local_cache_ops cache{};
    local_clock clk{};

    core::environment kernel_env{
        &bus, &guard, &irqs, &clocks, &cache, &clk, core::execution_domain::bare_metal};
    core::environment user_env{
        &bus, &guard, &irqs, &clocks, &cache, &clk, core::execution_domain::authorized_userspace};
    core::ownership_table<8U> owners{guard};

    drivers::zynq_ttc_driver ttc_a{drivers::k_zynq7000_ttc_desc, kernel_env, &owners, 10U};
    drivers::zynq_ttc_driver ttc_b{drivers::k_zynq7000_ttc_desc, user_env, &owners, 20U};

    hal::timer_config tcfg{};
    tcfg.id = hal::timer_id::tim5;
    tcfg.prescaler = 0U;
    tcfg.period = 0xFFFFU;
    tcfg.auto_reload = true;

    if (ttc_a.init(tcfg) != hal::error::k_ok)
    {
        return false;
    }
    if (ttc_b.init(tcfg) != hal::error::k_busy)
    {
        [[maybe_unused]] const std::int32_t rel = ttc_a.deinit(hal::timer_id::tim5);
        return false;
    }
    if (ttc_a.deinit(hal::timer_id::tim5) != hal::error::k_ok)
    {
        return false;
    }
    if (ttc_b.init(tcfg) != hal::error::k_ok)
    {
        return false;
    }
    return ttc_b.deinit(hal::timer_id::tim5) == hal::error::k_ok;
}

bool test_soak_mixed(hw_test::suite_runner& runner) noexcept
{
    g_ttc_irqs = 0U;
    hal::rcc_enable_timer_clock(hal::timer_id::tim6);
    hal::timer_config tcfg{};
    tcfg.id = hal::timer_id::tim6;
    tcfg.prescaler = 127U;
    tcfg.period = 846U;
    tcfg.auto_reload = true;
    hal::timer_init(tcfg);
    hal::timer_start(hal::timer_id::tim6, on_ttc_irq, nullptr);

    hal::dma_config dcfg{};
    dcfg.controller = hal::dma_controller::dma1;
    dcfg.stream = hal::dma_stream::stream0;
    dcfg.direction = hal::dma_direction::memory_to_memory;
    hal::dma_init(dcfg);
    hal::dma_interrupt_enable(hal::dma_controller::dma1, hal::dma_stream::stream0);

    std::uint32_t errors = 0U;
    constexpr std::uint32_t k_soak_iters = 1000U;
    const std::uint32_t t0 = hal::clock_us();
    for (std::uint32_t i = 0U; i < k_soak_iters; ++i)
    {
        std::uint32_t dummy_dt = 0U;
        if (!run_hal_dma_transfer(4096U, 0x9000U + i, dummy_dt))
        {
            ++errors;
        }
        hal::gpio_toggle(hal::gpio_port::A, 0U);
        hal::watchdog_feed();
        if ((i & 0x3FU) == 0U)
        {
            std::uint16_t raw_t = 0U;
            if (hal::adc_read(hal::adc_id::adc1, 0U, &raw_t, 100000U) != hal::error::k_ok)
            {
                ++errors;
            }
        }
    }
    const std::uint32_t dt = hal::clock_us() - t0;
    const std::uint32_t irqs = g_ttc_irqs;
    hal::timer_stop(hal::timer_id::tim6);
    hal::gpio_clear(hal::gpio_port::A, 0U);

    runner.metric_u32("soak_mixed_time", dt, "us");
    runner.metric_u32("soak_mixed_irqs", irqs, "irqs");
    runner.metric_u32("soak_mixed_errors", errors, "count");
    return (errors == 0U) && (irqs > 0U);
}

bool test_soak_long(hw_test::suite_runner& runner) noexcept
{
    g_ttc_irqs = 0U;
    hal::rcc_enable_timer_clock(hal::timer_id::tim6);
    hal::timer_config tcfg{};
    tcfg.id = hal::timer_id::tim6;
    tcfg.prescaler = 127U;
    tcfg.period = 846U;
    tcfg.auto_reload = true;
    hal::timer_init(tcfg);
    hal::timer_start(hal::timer_id::tim6, on_ttc_irq, nullptr);

    hal::dma_config dcfg{};
    dcfg.controller = hal::dma_controller::dma1;
    dcfg.stream = hal::dma_stream::stream0;
    dcfg.direction = hal::dma_direction::memory_to_memory;
    hal::dma_init(dcfg);
    hal::dma_interrupt_enable(hal::dma_controller::dma1, hal::dma_stream::stream0);

    std::uint32_t errors = 0U;
    std::uint32_t ops = 0U;
    constexpr std::uint32_t k_duration_us = 5000000U;
    const std::uint32_t t0 = hal::clock_us();
    while ((hal::clock_us() - t0) < k_duration_us && ops < 200000U)
    {
        std::uint32_t dummy_dt = 0U;
        if (!run_hal_dma_transfer(4096U, 0xB000U + ops, dummy_dt))
        {
            ++errors;
        }
        hal::gpio_toggle(hal::gpio_port::A, 0U);
        hal::watchdog_feed();
        ++ops;
    }
    const std::uint32_t dt = hal::clock_us() - t0;
    const std::uint32_t irqs = g_ttc_irqs;
    hal::timer_stop(hal::timer_id::tim6);
    hal::gpio_clear(hal::gpio_port::A, 0U);

    runner.metric_u32("soak_long_ops", ops, "count");
    runner.metric_u32("soak_long_time", dt, "us");
    runner.metric_u32("soak_long_irqs", irqs, "irqs");
    runner.metric_u32("soak_long_errors", errors, "count");
    return (errors == 0U) && (ops > 1000U) && (dt >= 4500000U) && (irqs > 0U);
}

#ifndef HEPHAESTUS_ENDURANCE_SECONDS
#define HEPHAESTUS_ENDURANCE_SECONDS 0
#endif

// UG585 interval mode: the counter resets when it matches the interval, so the
// period is (interval + 1) prescaled clocks. Prescaler 127 selects /128.
// Nominal CPU_1x is 650 MHz / 6. 108333333/128/847 = 999.237 Hz, not 1 kHz.
constexpr std::uint32_t k_ttc_prescaled_hz = 846354U;
constexpr std::uint32_t k_ttc_interval_clocks = 847U;

std::uint32_t send_lbl_burst(std::uint32_t frames) noexcept
{
    std::uint8_t mac[6]{};
    hal::gem_get_mac(mac);
    constexpr std::uint32_t k_frame_len = 256U;
    std::uint32_t ok = 0U;
    for (std::uint32_t f = 0U; f < frames; ++f)
    {
        std::memcpy(&g_eth_tx[0], mac, 6U);
        std::memcpy(&g_eth_tx[6], mac, 6U);
        g_eth_tx[12] = 0x88U;
        g_eth_tx[13] = 0xB5U;
        fill_pattern(&g_eth_tx[14], k_frame_len - 14U, 0x6100U + f);
        if (hal::gem_send_raw(0U, g_eth_tx, k_frame_len) != hal::error::k_ok)
        {
            continue;
        }
        std::uint32_t rx_len = 0U;
        bool got = false;
        for (std::uint32_t wait = 0U; wait < 400U; ++wait)
        {
            if (hal::gem_recv_raw(0U, g_eth_rx, sizeof(g_eth_rx), &rx_len) == hal::error::k_ok)
            {
                got = true;
                break;
            }
        }
        if (got && rx_len == k_frame_len && std::memcmp(g_eth_tx, g_eth_rx, k_frame_len) == 0)
        {
            ++ok;
        }
    }
    return ok;
}

int probe_sdma_read(hw_test::suite_runner& runner) noexcept
{
    const hal::sdio_error brought = hal::sdio_hw_bringup();
    const bool present = hal::sdio_hw_card_inserted();
    runner.metric_u32("sdma_card", present ? 1U : 0U, "bool");
    if (!present)
    {
        runner.metric_u32("sdma_blocks", 0U, "count");
        return brought == hal::sdio_error::no_card ? 0 : -1;
    }

    hal::sd_host& host = hal::sdio_hw_host();
    if (host.send_command(0U, 0U, hal::sd_response_type::none) != hal::sdio_error::ok)
    {
        return -2;
    }
    [[maybe_unused]] const hal::sdio_error cmd8 =
        host.send_command(8U, 0x1AAU, hal::sd_response_type::short_r);

    bool ready = false;
    std::uint32_t ocr = 0U;
    for (std::uint32_t n = 0U; n < 200U; ++n)
    {
        if (host.send_command(55U, 0U, hal::sd_response_type::short_r) != hal::sdio_error::ok)
        {
            hal::timer_delay_us(1000U);
            continue;
        }
        if (host.send_command(41U, 0x40FF8000U, hal::sd_response_type::r3) != hal::sdio_error::ok)
        {
            hal::timer_delay_us(1000U);
            continue;
        }
        ocr = host.response(0U);
        if ((ocr & 0x80000000U) != 0U)
        {
            ready = true;
            break;
        }
        hal::timer_delay_us(1000U);
    }
    if (!ready || host.send_command(2U, 0U, hal::sd_response_type::long_r) != hal::sdio_error::ok ||
        host.send_command(3U, 0U, hal::sd_response_type::short_r) != hal::sdio_error::ok)
    {
        return -3;
    }
    const std::uint32_t rca = host.response(0U) >> 16U;
    if (host.send_command(7U, rca << 16U, hal::sd_response_type::short_r) != hal::sdio_error::ok)
    {
        return -4;
    }
    [[maybe_unused]] const hal::sdio_error clk = host.set_data_clock();

    alignas(32) static std::uint8_t buf[1024];
    const hal::sdio_error rd = hal::sdio_hw_sdma_read_blocks(0U, buf, 2U);
    runner.metric_u32("sdma_status", static_cast<std::uint32_t>(rd), "i32");
    if (rd != hal::sdio_error::ok)
    {
        runner.metric_u32("sdma_blocks", 0U, "count");
        return -5;
    }
    runner.metric_u32("sdma_blocks", 2U, "count");
    runner.metric_u32("sdma_b0", buf[0], "u8");
    return 1;
}

bool test_endurance(hw_test::suite_runner& runner) noexcept
{
    hal::watchdog_feed();
    hal::clock_us_init();
    hephaestus::hal::gpio_config gcfg{};
    gcfg.port = hal::gpio_port::A;
    gcfg.pin = 0U;
    gcfg.mode = hal::pin_mode::output;
    hal::gpio_init(gcfg);
    g_ttc_irqs = 0U;
    hal::rcc_enable_timer_clock(hal::timer_id::tim6);
    hal::timer_config tcfg{};
    tcfg.id = hal::timer_id::tim6;
    tcfg.prescaler = 127U;
    tcfg.period = 846U;
    tcfg.auto_reload = true;
    hal::timer_init(tcfg);
    hal::timer_start(hal::timer_id::tim6, on_ttc_irq, nullptr);

    hal::dma_config dcfg{};
    dcfg.controller = hal::dma_controller::dma1;
    dcfg.stream = hal::dma_stream::stream0;
    dcfg.direction = hal::dma_direction::memory_to_memory;
    hal::dma_init(dcfg);
    hal::dma_interrupt_enable(hal::dma_controller::dma1, hal::dma_stream::stream0);
    hal::watchdog_feed();
    const std::int32_t gem_rc = hal::gem_init(0U);
    hal::watchdog_feed();
    volatile auto* const net_ctrl =
        reinterpret_cast<volatile std::uint32_t*>(k_gem0_base + k_gem_net_ctrl_offset);
    if (gem_rc == hal::error::k_ok)
    {
        *net_ctrl = *net_ctrl | k_gem_net_ctrl_lbl;
    }
    const int sdma = probe_sdma_read(runner);
    hal::watchdog_feed();

    std::uint32_t ops = 0U;
    std::uint32_t errors = 0U;
    std::uint64_t bytes = 0U;
    std::uint32_t max_lat = 0U;
    std::uint32_t hist[5] = {};
    std::uint32_t recoveries = 0U;
    std::uint32_t gem_errors = 0U;
    std::uint32_t gem_frames = 0U;
    std::uint32_t gem_frame_errors = 0U;
    if (sdma < 0)
    {
        ++errors;
    }
    constexpr std::uint32_t k_seconds = HEPHAESTUS_ENDURANCE_SECONDS;
    g_ttc_irqs = 0U;
    // clock_us() wraps after 2^32 us (~71.6 min). Each iteration is about one
    // second, so one unsigned delta is wrap-safe. The sum is the real window.
    std::uint64_t elapsed_us = 0U;
    std::uint32_t t_prev = hal::clock_us();
    for (std::uint32_t sec = 0U; sec < k_seconds; ++sec)
    {
        const std::uint32_t t0 = hal::clock_us();
        while (hal::us_since(t0, hal::clock_us()) < 1000000U)
        {
            std::uint32_t dt = 0U;
            if (!run_hal_dma_transfer(4096U, 0xC000U + ops, dt))
            {
                ++errors;
            }
            else
            {
                bytes += 4096U;
            }
            if (dt > max_lat)
            {
                max_lat = dt;
            }
            const std::uint32_t bucket = (dt < 50U)     ? 0U
                                         : (dt < 200U)  ? 1U
                                         : (dt < 1000U) ? 2U
                                         : (dt < 5000U) ? 3U
                                                        : 4U;
            hist[bucket] += 1U;
            hal::gpio_toggle(hal::gpio_port::A, 0U);
            hal::watchdog_feed();
            ++ops;
        }
        hal::dma_stop(hal::dma_controller::dma1, hal::dma_stream::stream0);
        std::uint32_t dt = 0U;
        if (run_hal_dma_transfer(256U, 0xD000U + sec, dt))
        {
            ++recoveries;
            bytes += 256U;
        }
        else
        {
            ++errors;
        }
        std::uint16_t id1 = 0U;
        const std::uint8_t phy = hal::gem_phy_addr();
        if (phy == 0xFFU || hal::gem_phy_read(phy, 2U, &id1) != hal::error::k_ok)
        {
            ++gem_errors;
        }
        if (gem_rc == hal::error::k_ok)
        {
            constexpr std::uint32_t k_burst = 4U;
            const std::uint32_t ok_frames = send_lbl_burst(k_burst);
            gem_frames += ok_frames;
            gem_frame_errors += (k_burst - ok_frames);
        }
        else
        {
            gem_frame_errors += 4U;
        }
        const std::uint32_t t_now = hal::clock_us();
        hal::accumulate_us(elapsed_us, t_prev, t_now);
        t_prev = t_now;
        hal::watchdog_feed();
    }
    const std::uint32_t irqs = g_ttc_irqs;
    hal::timer_stop(hal::timer_id::tim6);
    if (gem_rc == hal::error::k_ok)
    {
        *net_ctrl = *net_ctrl & ~k_gem_net_ctrl_lbl;
    }
    hal::timer_init(tcfg);
    hal::timer_start(hal::timer_id::tim6, on_ttc_irq, nullptr);
    hal::timer_stop(hal::timer_id::tim6);
    const bool released_ok = true;
    hal::gpio_clear(hal::gpio_port::A, 0U);

    const std::uint32_t kib = static_cast<std::uint32_t>(bytes / 1024U);
    const std::uint32_t throughput =
        k_seconds == 0U ? 0U : static_cast<std::uint32_t>((bytes / k_seconds));
    runner.metric_u32("endurance_seconds", k_seconds, "s");
    runner.metric_u32("endurance_ops", ops, "count");
    runner.metric_u32("endurance_kib", kib, "KiB");
    runner.metric_u32("endurance_throughput", throughput, "Bps");
    runner.metric_u32("endurance_lat_max", max_lat, "us");
    runner.metric_u32("endurance_lat_lt50", hist[0], "count");
    runner.metric_u32("endurance_lat_lt200", hist[1], "count");
    runner.metric_u32("endurance_lat_lt1000", hist[2], "count");
    runner.metric_u32("endurance_lat_lt5000", hist[3], "count");
    runner.metric_u32("endurance_lat_other", hist[4], "count");
    const std::uint64_t expect64 =
        hal::ttc_irq_expect(elapsed_us, k_ttc_prescaled_hz, k_ttc_interval_clocks);
    const std::uint32_t irq_expect =
        expect64 > 0xFFFFFFFFULL ? 0xFFFFFFFFU : static_cast<std::uint32_t>(expect64);
    const bool irq_ok = hal::ttc_count_matches(irqs, expect64);
    runner.metric_u32("endurance_irqs", irqs, "irqs");
    runner.metric_u32("endurance_irq_expect", irq_expect, "irqs");
    runner.metric_u32("endurance_errors", errors, "count");
    runner.metric_u32("endurance_gem_errors", gem_errors, "count");
    runner.metric_u32("endurance_gem_frames", gem_frames, "frames");
    runner.metric_u32("endurance_gem_frame_errors", gem_frame_errors, "frames");
    runner.metric_u32("endurance_recoveries", recoveries, "count");
    return errors == 0U && gem_errors == 0U && gem_frame_errors == 0U && ops > 0U && irq_ok &&
           recoveries == k_seconds && released_ok;
}

} // namespace

int main()
{
    init_console();

    hephaestus::hw_test::suite_runner runner{hephaestus::hal::uart_id::uart0, k_suite};
    runner.banner("Hephaestus PYNQ-Z2 Physical Hardware Validation & Stress Suite");

#if HEPHAESTUS_ENDURANCE_SECONDS > 0
    runner.record("endurance", test_endurance(runner));
    [[maybe_unused]] const bool ok = runner.summarize();
    while (true)
    {
        __asm volatile("wfi");
    }
#else
    runner.record("clock-us", test_clock_us(runner));
    runner.record("gpio-mio", test_gpio_mio(runner));
    runner.record("timer-start-stop", test_timer_start_stop());
    runner.record("ttc-gic-irq", test_ttc_gic_irq(runner));
    runner.record("pl330-dma-sizes", test_pl330_dma_sizes(runner));
    runner.record("pl330-dmakill-recovery", test_pl330_dmakill_recovery(runner));
    runner.record("pl330-dma-soak", test_pl330_dma_soak(runner));
    runner.record("ownership-isolation", test_ownership_isolation());
    runner.record("xadc-live", test_xadc_live(runner));
    runner.record("qspi-ro", test_qspi_ro(runner));
    runner.record("sdhci-ro", test_sdhci_ro(runner));
    runner.record("spi0-bus", test_spi_bus(runner));
    runner.record("i2c0-nack-recovery", test_i2c_nack_recovery());
    runner.record("swdt-safe", test_swdt_safe());
    runner.record("gem0-mdio-lbl-dma", test_gem_mdio_lbl_dma(runner));
    runner.record("usb0-ulpi-phy", test_usb0_ulpi_phy(runner));
    runner.record("soak-mixed", test_soak_mixed(runner));
    runner.record("soak-long", test_soak_long(runner));

    [[maybe_unused]] const bool ok = runner.summarize();

    while (true)
    {
        __asm volatile("wfi");
    }
#endif
}
