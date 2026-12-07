// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Standalone H743 image. Enables the Cortex-M7 data cache, then checks that a
// 32-byte BDMA copy publishes the destination and leaves the next SRAM4 line
// untouched. Not part of the endurance image. Do not flash it while another
// board session owns the probe. A successful link is not a silicon result.

#include "common/stm32_suite_common.hpp"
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

bool test_bdma_dcache_lines(hephaestus::hw_test::suite_runner& runner) noexcept
{
    auto* src = reinterpret_cast<std::uint8_t*>(k_sram4);
    auto* sentinel = reinterpret_cast<std::uint8_t*>(k_sram4 + 32U);
    auto* dst = reinterpret_cast<std::uint8_t*>(k_sram4 + 64U);

    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        sentinel[i] = 0x5AU;
    }
    reg(k_dccmvac) = k_sram4 + 32U;
    __asm volatile("dsb" ::: "memory");
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        sentinel[i] = 0xC3U;
    }

    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        dst[i] = 0xFFU;
        src[i] = static_cast<std::uint8_t>(0xA0U + i);
    }

    const std::int32_t rc = hephaestus::hal::bdma_copy(src, dst, 32U);
    const std::uint8_t dst0 = dst[0];
    const std::uint8_t sentinel0 = sentinel[0];
    runner.metric_u32("bdma_rc", static_cast<std::uint32_t>(rc), "i32");
    runner.metric_u32("dst0", dst0, "u8");
    runner.metric_u32("sentinel0", sentinel0, "u8");
    runner.metric_u32("ccr_dc", (reg(k_scb_ccr) >> 16U) & 1U, "u1");
    return rc == hephaestus::hal::error::k_ok && dst0 == 0xA0U && sentinel0 == 0xC3U;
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
