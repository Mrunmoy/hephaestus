// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// H743-only checks that are not part of the Renode image: BDMA M2M and
// timer-triggered ADC DMA. Non-destructive. No SPI6/I2C4 pin loopback.

#include "common/stm32_suite_common.hpp"
#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/dma.hpp"

namespace
{
volatile std::uint8_t g_adc_flags = 0U;

void on_adc_dma(void* /* arg */, std::uint8_t flags) noexcept
{
    g_adc_flags = static_cast<std::uint8_t>(g_adc_flags | flags);
}

bool test_bdma_copy(hephaestus::hw_test::suite_runner& runner) noexcept
{
    // BDMA can master D3 SRAM4 only (RM0433 §16.1). AXI SRAM returns a transfer error.
    auto* src = reinterpret_cast<std::uint8_t*>(0x38000000U);
    auto* dst = reinterpret_cast<std::uint8_t*>(0x38000020U);
    for (std::uint8_t i = 0U; i < 16U; ++i)
    {
        src[i] = static_cast<std::uint8_t>(0xA0U + i);
        dst[i] = 0U;
    }
    const std::int32_t rc = hephaestus::hal::bdma_copy(src, dst, 16U);
    runner.metric_u32("bdma_rc", static_cast<std::uint32_t>(rc), "i32");
    runner.metric_u32("bdma_dst0", dst[0], "u8");
    if (rc != hephaestus::hal::error::k_ok)
    {
        return false;
    }
    for (std::uint8_t i = 0U; i < 16U; ++i)
    {
        if (dst[i] != src[i])
        {
            return false;
        }
    }
    return true;
}

bool test_adc_timer_dma(hephaestus::hw_test::suite_runner& runner) noexcept
{
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc1;
    cfg.resolution = hephaestus::hal::adc_resolution::bits12;
    hephaestus::hal::adc_init(cfg);

    alignas(4) static std::uint16_t samples[8];
    for (std::uint16_t& sample : samples)
    {
        sample = 0U;
    }
    g_adc_flags = 0U;

    hephaestus::hal::adc_dma_config dma{};
    dma.id = cfg.id;
    dma.channel = 0U;
    dma.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    dma.edge = hephaestus::hal::adc_trigger_edge::rising;
    dma.samples = samples;
    dma.sample_count = 8U;
    dma.dma_notify = &on_adc_dma;
    dma.dma_notify_arg = nullptr;
    hephaestus::hal::adc_dma_init(dma);
    hephaestus::hal::adc_dma_start(cfg.id);

    hephaestus::hal::rcc_enable_timer_clock(hephaestus::hal::timer_id::tim3);
    hephaestus::hal::timer_config timer{};
    timer.id = hephaestus::hal::timer_id::tim3;
    timer.prescaler = 199U;
    timer.period = 199U;
    timer.auto_reload = true;
    hephaestus::hal::timer_init(timer);
    hephaestus::hal::timer_set_trgo(hephaestus::hal::timer_id::tim3,
                                    hephaestus::hal::timer_trgo::update);
    hephaestus::hal::timer_start(hephaestus::hal::timer_id::tim3, nullptr, nullptr);

    const std::uint32_t t0 = hephaestus::hal::clock_us();
    constexpr std::uint8_t k_both = static_cast<std::uint8_t>(hephaestus::hal::k_dma_flag_half |
                                                              hephaestus::hal::k_dma_flag_complete);
    while ((g_adc_flags & k_both) != k_both && (hephaestus::hal::clock_us() - t0) < 200000U)
    {
    }

    hephaestus::hal::timer_stop(hephaestus::hal::timer_id::tim3);
    auto* const adc_cr = reinterpret_cast<volatile std::uint32_t*>(0x40022008U);
    auto* const adc_cfgr = reinterpret_cast<volatile std::uint32_t*>(0x4002200CU);
    auto* const dma_cr = reinterpret_cast<volatile std::uint32_t*>(0x40020470U);
    auto* const tim_cr1 = reinterpret_cast<volatile std::uint32_t*>(0x40000400U);
    runner.metric_u32("adc_cr", *adc_cr, "u32");
    runner.metric_u32("adc_cfgr", *adc_cfgr, "u32");
    runner.metric_u32("dma_cr", *dma_cr, "u32");
    runner.metric_u32("tim3_cr1", *tim_cr1, "u32");
    runner.metric_u32("adc_sample0", samples[0], "u16");
    hephaestus::hal::adc_dma_stop(cfg.id);
    runner.metric_u32("adc_dma_flags", g_adc_flags, "u8");
    const bool both = (g_adc_flags & hephaestus::hal::k_dma_flag_half) != 0U &&
                      (g_adc_flags & hephaestus::hal::k_dma_flag_complete) != 0U;
    return both;
}
} // namespace

int main()
{
    hephaestus::hw_test::init_stm32_usart1_console();
    hephaestus::hal::clock_us_init();
    hephaestus::hw_test::suite_runner runner{hephaestus::hal::uart_id::usart1, "stm32h743-silicon"};
    runner.banner("Hephaestus H743 BDMA and timer ADC");
    runner.record("bdma-m2m", test_bdma_copy(runner));
    runner.record("adc-tim3-dma", test_adc_timer_dma(runner));
    [[maybe_unused]] const bool ok = runner.summarize();
    while (true)
    {
        __asm volatile("wfi");
    }
}
