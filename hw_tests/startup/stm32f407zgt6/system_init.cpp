// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F407ZGT6 clock initialization with bounded wait and HSI fallback for QEMU/Renode.

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

namespace
{

constexpr std::uintptr_t k_rcc_base = 0x40023800U;
constexpr std::uintptr_t k_flash_base = 0x40023C00U;
constexpr std::uintptr_t k_pwr_base = 0x40007000U;

constexpr std::uint32_t k_rcc_cr = 0x00U;
constexpr std::uint32_t k_rcc_pllcfgr = 0x04U;
constexpr std::uint32_t k_rcc_cfgr = 0x08U;
constexpr std::uint32_t k_rcc_apb1enr = 0x40U;
constexpr std::uint32_t k_flash_acr = 0x00U;
constexpr std::uint32_t k_pwr_cr = 0x00U;

constexpr std::uint32_t k_rcc_cr_hseon = 1U << 16U;
constexpr std::uint32_t k_rcc_cr_hserdy = 1U << 17U;
constexpr std::uint32_t k_rcc_cr_pllon = 1U << 24U;
constexpr std::uint32_t k_rcc_cr_pllrdy = 1U << 25U;

constexpr std::uint32_t k_rcc_cfgr_sw = 0x3U;
constexpr std::uint32_t k_rcc_cfgr_sw_pll = 0x2U;
constexpr std::uint32_t k_rcc_cfgr_sws = 0x3U << 2U;
constexpr std::uint32_t k_rcc_cfgr_sws_pll = 0x2U << 2U;

constexpr std::uint32_t k_rcc_apb1enr_pwren = 1U << 28U;
constexpr std::uint32_t k_pwr_cr_vos = 1U << 14U;

constexpr std::uint32_t k_pll_m = 8U;
constexpr std::uint32_t k_pll_n = 336U;
constexpr std::uint32_t k_pll_p = 0U;
constexpr std::uint32_t k_pll_q = 7U;
constexpr std::uint32_t k_pll_src_hse = 1U << 22U;

constexpr std::uint32_t k_flash_latency5_ws = 5U;
constexpr std::uint32_t k_flash_prefetch_en = 1U << 8U;
constexpr std::uint32_t k_flash_icache_en = 1U << 9U;
constexpr std::uint32_t k_flash_dcache_en = 1U << 10U;

constexpr std::uint32_t k_cfgr_ppre1_div4 = 0x5U << 10U;
constexpr std::uint32_t k_cfgr_ppre2_div2 = 0x4U << 13U;
constexpr std::uintptr_t k_cpacr = 0xE000ED88U;
constexpr std::uint32_t k_wait_spins = 25000U;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool wait_bits(std::uintptr_t base, std::uint32_t offset, std::uint32_t mask,
               std::uint32_t expected) noexcept
{
    for (std::uint32_t i = 0U; i < k_wait_spins; ++i)
    {
        if ((reg(base + offset) & mask) == expected)
        {
            return true;
        }
    }
    return false;
}

void set_hsi_clocks() noexcept
{
    system_core_clock = 16000000U;
    g_apb1_clock = 16000000U;
    g_apb2_clock = 16000000U;
}

} // namespace

extern "C"
{
    std::uint32_t system_core_clock = 168000000U;
    std::uint32_t g_apb1_clock = 42000000U;
    std::uint32_t g_apb2_clock = 84000000U;
}

extern "C" void system_init()
{
    reg(k_cpacr) |= (0xFU << 20U);
    reg(k_rcc_base + k_rcc_apb1enr) |= k_rcc_apb1enr_pwren;
    reg(k_pwr_base + k_pwr_cr) |= k_pwr_cr_vos;

    reg(k_rcc_base + k_rcc_cr) |= k_rcc_cr_hseon;
    if (!wait_bits(k_rcc_base, k_rcc_cr, k_rcc_cr_hserdy, k_rcc_cr_hserdy))
    {
        set_hsi_clocks();
        return;
    }

    reg(k_flash_base + k_flash_acr) =
        k_flash_latency5_ws | k_flash_prefetch_en | k_flash_icache_en | k_flash_dcache_en;

    std::uint32_t cfgr = reg(k_rcc_base + k_rcc_cfgr);
    cfgr &= ~((0xFU << 4U) | (0x7U << 10U) | (0x7U << 13U));
    cfgr |= k_cfgr_ppre1_div4 | k_cfgr_ppre2_div2;
    reg(k_rcc_base + k_rcc_cfgr) = cfgr;

    reg(k_rcc_base + k_rcc_pllcfgr) =
        k_pll_m | (k_pll_n << 6U) | (k_pll_p << 16U) | k_pll_src_hse | (k_pll_q << 24U);

    reg(k_rcc_base + k_rcc_cr) |= k_rcc_cr_pllon;
    if (!wait_bits(k_rcc_base, k_rcc_cr, k_rcc_cr_pllrdy, k_rcc_cr_pllrdy))
    {
        set_hsi_clocks();
        return;
    }

    cfgr = reg(k_rcc_base + k_rcc_cfgr);
    cfgr &= ~k_rcc_cfgr_sw;
    cfgr |= k_rcc_cfgr_sw_pll;
    reg(k_rcc_base + k_rcc_cfgr) = cfgr;

    if (!wait_bits(k_rcc_base, k_rcc_cfgr, k_rcc_cfgr_sws, k_rcc_cfgr_sws_pll))
    {
        set_hsi_clocks();
        return;
    }

    system_core_clock = 168000000U;
    g_apb1_clock = 42000000U;
    g_apb2_clock = 84000000U;
}
