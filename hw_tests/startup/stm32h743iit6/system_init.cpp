// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743IIT6 clock initialization with bounded wait and HSI 64 MHz fallback for Renode.

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

namespace
{

constexpr std::uintptr_t k_rcc_base = 0x58024400U;
constexpr std::uintptr_t k_pwr_base = 0x58024800U;
constexpr std::uintptr_t k_flash_acr = 0x52002000U;

constexpr std::uint32_t k_rcc_cr = 0x00U;
constexpr std::uint32_t k_rcc_cfgr = 0x10U;
constexpr std::uint32_t k_rcc_d1cfgr = 0x18U;
constexpr std::uint32_t k_rcc_d2cfgr = 0x1CU;
constexpr std::uint32_t k_rcc_d3cfgr = 0x20U;
constexpr std::uint32_t k_rcc_pllckselr = 0x28U;
constexpr std::uint32_t k_rcc_pllcfgr = 0x2CU;
constexpr std::uint32_t k_rcc_pll1divr = 0x30U;
constexpr std::uint32_t k_rcc_apb4enr = 0xF4U;

constexpr std::uint32_t k_pwr_cr3 = 0x0CU;
constexpr std::uint32_t k_pwr_d3cr = 0x18U;

constexpr std::uintptr_t k_cpacr = 0xE000ED88U;
constexpr std::uintptr_t k_scb_ccr = 0xE000ED14U;
constexpr std::uintptr_t k_iciallu = 0xE000EF50U;
constexpr std::uint32_t k_wait_spins = 25000U;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool wait_mask(std::uintptr_t addr, std::uint32_t mask) noexcept
{
    for (std::uint32_t i = 0U; i < k_wait_spins; ++i)
    {
        if ((reg(addr) & mask) != 0U)
        {
            return true;
        }
    }
    return false;
}

void enable_i_cache() noexcept
{
    reg(k_iciallu) = 0U;
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
    reg(k_scb_ccr) |= (1U << 17U);
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
}

void set_hsi_clocks() noexcept
{
    system_core_clock = 64000000U;
    g_apb1_clock = 64000000U;
    g_apb2_clock = 64000000U;
    enable_i_cache();
}

} // namespace

extern "C"
{
    std::uint32_t system_core_clock = 400000000U;
    std::uint32_t g_apb1_clock = 100000000U;
    std::uint32_t g_apb2_clock = 100000000U;
}

extern "C" void system_init()
{
    reg(k_cpacr) |= (0xFU << 20U);

    reg(k_rcc_base + k_rcc_apb4enr) |= (1U << 4U);
    std::uint32_t cr3 = reg(k_pwr_base + k_pwr_cr3);
    cr3 &= ~1U;
    cr3 |= (1U << 1U);
    reg(k_pwr_base + k_pwr_cr3) = cr3;
    if (!wait_mask(k_pwr_base + k_pwr_d3cr, 1U << 13U))
    {
        set_hsi_clocks();
        return;
    }

    std::uint32_t d3cr = reg(k_pwr_base + k_pwr_d3cr);
    d3cr &= ~(3U << 14U);
    d3cr |= (3U << 14U);
    reg(k_pwr_base + k_pwr_d3cr) = d3cr;
    if (!wait_mask(k_pwr_base + k_pwr_d3cr, 1U << 13U))
    {
        set_hsi_clocks();
        return;
    }

    reg(k_rcc_base + k_rcc_cr) |= (1U << 16U);
    if (!wait_mask(k_rcc_base + k_rcc_cr, 1U << 17U))
    {
        set_hsi_clocks();
        return;
    }

    reg(k_flash_acr) = 4U | (2U << 4U);
    reg(k_rcc_base + k_rcc_d1cfgr) = (8U << 0U) | (4U << 4U);
    reg(k_rcc_base + k_rcc_d2cfgr) = (4U << 4U) | (4U << 8U);
    reg(k_rcc_base + k_rcc_d3cfgr) = (4U << 4U);

    reg(k_rcc_base + k_rcc_cr) |= 1U;
    reg(k_rcc_base + k_rcc_cfgr) &= ~0x7U;
    reg(k_rcc_base + k_rcc_cr) &= ~((1U << 24U) | (1U << 26U) | (1U << 28U));

    std::uint32_t ckse = reg(k_rcc_base + k_rcc_pllckselr);
    ckse &= ~0x3U;
    ckse |= 0x2U;
    ckse &= ~(0x3FU << 4U);
    ckse |= (5U << 4U);
    reg(k_rcc_base + k_rcc_pllckselr) = ckse;

    reg(k_rcc_base + k_rcc_pllcfgr) = (2U << 2U) | (1U << 16U) | (1U << 17U) | (1U << 18U);
    reg(k_rcc_base + k_rcc_pll1divr) = (159U) | (1U << 9U) | (3U << 16U) | (1U << 24U);

    reg(k_rcc_base + k_rcc_cr) |= (1U << 24U);
    if (!wait_mask(k_rcc_base + k_rcc_cr, 1U << 25U))
    {
        set_hsi_clocks();
        return;
    }

    std::uint32_t cfgr = reg(k_rcc_base + k_rcc_cfgr);
    cfgr &= ~0x7U;
    cfgr |= 0x3U;
    reg(k_rcc_base + k_rcc_cfgr) = cfgr;
    if (!wait_mask(k_rcc_base + k_rcc_cfgr, 0x3U << 3U))
    {
        set_hsi_clocks();
        return;
    }

    system_core_clock = 400000000U;
    g_apb1_clock = 100000000U;
    g_apb2_clock = 100000000U;
    enable_i_cache();
}
