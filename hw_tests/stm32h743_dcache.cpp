// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Standalone H743 image. Enables the Cortex-M7 data cache, then checks a
// 32-byte BDMA copy, the whole neighbouring dirty line, a second copy, and
// a stop of an armed channel followed by another copy. Not part of the
// endurance image. Do not flash it while another board session owns the probe.
// A successful link is not a silicon result.

#include "common/stm32_suite_common.hpp"
#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/dma.hpp"

namespace
{

constexpr std::uintptr_t k_scb_ccr = 0xE000ED14U;
constexpr std::uintptr_t k_ccsidr = 0xE000ED80U;
constexpr std::uintptr_t k_csselr = 0xE000ED84U;
constexpr std::uintptr_t k_dcisw = 0xE000EF60U;
constexpr std::uintptr_t k_dccmvac = 0xE000EF68U;
constexpr std::uintptr_t k_sram4 = 0x38000000U;
constexpr std::uintptr_t k_bdma_ccr0 = 0x58025408U;
constexpr std::uintptr_t k_adc3_dr = 0x58026040U;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void enable_dcache() noexcept
{
    reg(k_csselr) = 0U;
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
    const std::uint32_t ccsidr = reg(k_ccsidr);
    const std::uint32_t sets = (ccsidr >> 13U) & 0x7FFFU;
    const std::uint32_t ways = (ccsidr >> 3U) & 0x3FFU;
    for (std::uint32_t set = 0U; set <= sets; ++set)
    {
        for (std::uint32_t way = 0U; way <= ways; ++way)
        {
            reg(k_dcisw) = (set << 5U) | (way << 30U);
        }
    }
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
    reg(k_scb_ccr) |= (1U << 16U);
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
}

bool line_matches(const std::uint8_t* bytes, const std::uint8_t* expect) noexcept
{
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        if (bytes[i] != expect[i])
        {
            return false;
        }
    }
    return true;
}

std::uint32_t first_mismatch(const std::uint8_t* bytes, const std::uint8_t* expect) noexcept
{
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        if (bytes[i] != expect[i])
        {
            return i;
        }
    }
    return 32U;
}

bool copy_pattern(std::uint8_t* src, std::uint8_t* dst, std::uint8_t base,
                  std::int32_t* out_rc) noexcept
{
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        src[i] = static_cast<std::uint8_t>(base + i);
        dst[i] = 0xFFU;
    }
    *out_rc = hephaestus::hal::bdma_copy(src, dst, 32U);
    return *out_rc == hephaestus::hal::error::k_ok && line_matches(dst, src);
}

bool test_bdma_dcache_lines(hephaestus::hw_test::suite_runner& runner) noexcept
{
    auto* src = reinterpret_cast<std::uint8_t*>(k_sram4);
    auto* sentinel = reinterpret_cast<std::uint8_t*>(k_sram4 + 32U);
    auto* dst = reinterpret_cast<std::uint8_t*>(k_sram4 + 64U);
    auto* spare = reinterpret_cast<std::uint8_t*>(k_sram4 + 96U);

    std::uint8_t expect_sentinel[32];
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        sentinel[i] = 0x5AU;
        spare[i] = 0U;
        expect_sentinel[i] = 0xC3U;
    }
    reg(k_dccmvac) = k_sram4 + 32U;
    __asm volatile("dsb" ::: "memory");
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        sentinel[i] = 0xC3U;
    }

    std::int32_t rc0 = 0;
    const bool first = copy_pattern(src, dst, 0xA0U, &rc0);
    const std::uint32_t miss0 = first_mismatch(dst, src);
    const std::uint32_t sent0 = first_mismatch(sentinel, expect_sentinel);

    std::int32_t rc1 = 0;
    const bool second = copy_pattern(src, dst, 0x40U, &rc1);
    const std::uint32_t miss1 = first_mismatch(dst, src);
    const std::uint32_t sent1 = first_mismatch(sentinel, expect_sentinel);

    // RM0433 Table 128 request 17 does not fire here, so the channel stays
    // enabled until stop. The spare line is not the destination under test.
    const std::int32_t arm_rc =
        hephaestus::hal::bdma_arm(0U, hephaestus::drivers::k_bdma_req_adc3, k_adc3_dr,
                                  reinterpret_cast<std::uintptr_t>(spare), 32U);
    const std::uint32_t en_armed = reg(k_bdma_ccr0) & 1U;
    const std::int32_t stop_rc = hephaestus::hal::bdma_stop(0U);
    const std::uint32_t en_stopped = reg(k_bdma_ccr0) & 1U;

    std::int32_t rc2 = 0;
    const bool recovered = copy_pattern(src, dst, 0x10U, &rc2);
    const std::uint32_t miss2 = first_mismatch(dst, src);
    const std::uint32_t sent2 = first_mismatch(sentinel, expect_sentinel);

    runner.metric_u32("bdma_rc0", static_cast<std::uint32_t>(rc0), "i32");
    runner.metric_u32("dst_miss0", miss0, "u32");
    runner.metric_u32("sentinel_miss0", sent0, "u32");
    runner.metric_u32("bdma_rc1", static_cast<std::uint32_t>(rc1), "i32");
    runner.metric_u32("dst_miss1", miss1, "u32");
    runner.metric_u32("sentinel_miss1", sent1, "u32");
    runner.metric_u32("arm_rc", static_cast<std::uint32_t>(arm_rc), "i32");
    runner.metric_u32("en_armed", en_armed, "u1");
    runner.metric_u32("stop_rc", static_cast<std::uint32_t>(stop_rc), "i32");
    runner.metric_u32("en_stopped", en_stopped, "u1");
    runner.metric_u32("bdma_rc2", static_cast<std::uint32_t>(rc2), "i32");
    runner.metric_u32("dst_miss2", miss2, "u32");
    runner.metric_u32("sentinel_miss2", sent2, "u32");
    runner.metric_u32("ccr_dc", (reg(k_scb_ccr) >> 16U) & 1U, "u1");
    return first && second && recovered && sent0 == 32U && sent1 == 32U && sent2 == 32U &&
           arm_rc == hephaestus::hal::error::k_ok && en_armed == 1U &&
           stop_rc == hephaestus::hal::error::k_ok && en_stopped == 0U &&
           ((reg(k_scb_ccr) >> 16U) & 1U) == 1U;
}

} // namespace

int main()
{
    enable_dcache();
    hephaestus::hw_test::init_stm32_usart1_console();
    hephaestus::hal::clock_us_init();
    hephaestus::hw_test::suite_runner runner{hephaestus::hal::uart_id::usart1, "stm32h743-dcache"};
    runner.banner("Hephaestus H743 data-cache BDMA");
    runner.record("bdma-dcache-lines", test_bdma_dcache_lines(runner));
    [[maybe_unused]] const bool ok = runner.summarize();
    while (true)
    {
        __asm volatile("wfi");
    }
}
