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
    // Circular TC leaves EN set. The CPU window is half, then full, not complete.
    constexpr std::uint8_t k_visible = static_cast<std::uint8_t>(hephaestus::hal::k_dma_flag_half |
                                                                 hephaestus::hal::k_dma_flag_full);
    while ((g_adc_flags & k_visible) != k_visible && (hephaestus::hal::clock_us() - t0) < 200000U)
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
    const std::uint8_t flags_while_enabled = g_adc_flags;
    runner.metric_u32("adc_dma_flags", flags_while_enabled, "u8");
    hephaestus::hal::adc_dma_stop(cfg.id);
    const std::uint32_t dma_cr_after = *dma_cr;
    runner.metric_u32("dma_cr_after_stop", dma_cr_after, "u32");
    const bool windows = (flags_while_enabled & hephaestus::hal::k_dma_flag_half) != 0U &&
                         (flags_while_enabled & hephaestus::hal::k_dma_flag_full) != 0U &&
                         (flags_while_enabled & hephaestus::hal::k_dma_flag_complete) == 0U;
    return windows && (dma_cr_after & 1U) == 0U;
}

bool test_adc3_dma_route(hephaestus::hw_test::suite_runner& runner) noexcept
{
    // RM0433 Table 103 and Table 124: adc3_dma is DMAMUX1 request 115 on
    // DMA2 stream 6. The peripheral address is ADC3_DR at 0x58026040.
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc3;
    cfg.resolution = hephaestus::hal::adc_resolution::bits12;
    hephaestus::hal::adc_init(cfg);

    alignas(4) static std::uint16_t samples[8];
    hephaestus::hal::adc_dma_config dma{};
    dma.id = cfg.id;
    dma.channel = 0U;
    dma.trigger = hephaestus::hal::adc_ext_trigger::tim3_trgo;
    dma.edge = hephaestus::hal::adc_trigger_edge::rising;
    dma.samples = samples;
    dma.sample_count = 8U;
    hephaestus::hal::adc_dma_init(dma);
    auto* const mux = reinterpret_cast<volatile std::uint32_t*>(0x40020800U + (14U * 4U));
    auto* const par = reinterpret_cast<volatile std::uint32_t*>(0x40020400U + 0xA0U + 0x08U);
    auto* const scr = reinterpret_cast<volatile std::uint32_t*>(0x40020400U + 0xA0U);
    hephaestus::hal::adc_dma_start(cfg.id);
    const std::uint32_t en_before = *scr & 1U;
    hephaestus::hal::adc_dma_stop(cfg.id);
    const std::uint32_t en_after = *scr & 1U;
    // dma_stop disarms the ADC. Recovery is a new init once EN has dropped.
    hephaestus::hal::adc_dma_init(dma);
    hephaestus::hal::adc_dma_start(cfg.id);
    const std::uint32_t en_restart = *scr & 1U;
    hephaestus::hal::adc_dma_stop(cfg.id);

    runner.metric_u32("adc3_mux", *mux, "u32");
    runner.metric_u32("adc3_par", *par, "u32");
    runner.metric_u32("adc3_en", en_before, "u1");
    runner.metric_u32("adc3_en_after", en_after, "u1");
    runner.metric_u32("adc3_en_restart", en_restart, "u1");
    runner.metric_u32("adc3_en_final", *scr & 1U, "u1");
    return (*mux & 0x7FU) == 115U && *par == 0x58026040U && en_before == 1U && en_after == 0U &&
           en_restart == 1U && (*scr & 1U) == 0U;
}

bool test_adc3_vrefint_dma(hephaestus::hw_test::suite_runner& runner) noexcept
{
    // RM0433 Table 209: ADC3 VINP[19] is VREFINT. §25.7.2 VREFEN is bit 22 and
    // is written while the ADC is disabled. No external pin is used.
    hephaestus::hal::adc_config cfg{};
    cfg.id = hephaestus::hal::adc_id::adc3;
    cfg.resolution = hephaestus::hal::adc_resolution::bits12;
    cfg.sample_time = hephaestus::hal::adc_sample_time::cycles480;
    cfg.enable_vrefint = true;
    hephaestus::hal::adc_init(cfg);

    auto* const ccr = reinterpret_cast<volatile std::uint32_t*>(0x58026308U);
    const std::uint32_t vrefen = (*ccr >> 22U) & 1U;

    std::uint16_t polled = 0U;
    const std::int32_t read_rc = hephaestus::hal::adc_read(cfg.id, 19U, &polled, 1000000U);

    alignas(32) static std::uint16_t samples[4];
    for (std::uint16_t& sample : samples)
    {
        sample = 0U;
    }
    const std::int32_t dma_rc =
        hephaestus::hal::adc_transfer_dma(cfg.id, samples, 4U, false, 1000000U);

    std::uint16_t lo = samples[0];
    std::uint16_t hi = samples[0];
    for (std::uint16_t sample : samples)
    {
        if (sample < lo)
        {
            lo = sample;
        }
        if (sample > hi)
        {
            hi = sample;
        }
    }
    const std::uint32_t spread = static_cast<std::uint32_t>(hi - lo);
    const std::uint32_t delta = (polled > samples[0])
                                    ? static_cast<std::uint32_t>(polled - samples[0])
                                    : static_cast<std::uint32_t>(samples[0] - polled);
    const bool in_band = polled >= 400U && polled <= 3500U && lo >= 400U && hi <= 3500U;

    runner.metric_u32("adc3_vrefen", vrefen, "u1");
    runner.metric_u32("adc3_read_rc", static_cast<std::uint32_t>(read_rc), "i32");
    runner.metric_u32("adc3_polled", polled, "u16");
    runner.metric_u32("adc3_dma_rc", static_cast<std::uint32_t>(dma_rc), "i32");
    runner.metric_u32("adc3_dma0", samples[0], "u16");
    runner.metric_u32("adc3_dma1", samples[1], "u16");
    runner.metric_u32("adc3_dma2", samples[2], "u16");
    runner.metric_u32("adc3_dma3", samples[3], "u16");
    runner.metric_u32("adc3_spread", spread, "u16");
    runner.metric_u32("adc3_delta", delta, "u16");
    return vrefen == 1U && read_rc == hephaestus::hal::error::k_ok &&
           dma_rc == hephaestus::hal::error::k_ok && in_band && spread <= 80U && delta <= 80U;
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
    runner.record("adc3-dma2-route", test_adc3_dma_route(runner));
    runner.record("adc3-vrefint-dma", test_adc3_vrefint_dma(runner));
    [[maybe_unused]] const bool ok = runner.summarize();
    while (true)
    {
        __asm volatile("wfi");
    }
}
