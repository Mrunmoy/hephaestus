// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS clock setup for bare-metal validation suites (PYNQ-Z2 / QEMU / Renode).

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

namespace
{

constexpr std::uintptr_t k_slcr_base = 0xF8000000U;
constexpr std::uint32_t k_slcr_lock = 0x004U;
constexpr std::uint32_t k_slcr_unlock = 0x008U;
constexpr std::uint32_t k_slcr_lock_key = 0x0000767BU;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0DU;
constexpr std::uint32_t k_arm_pll_ctrl = 0x100U;
constexpr std::uint32_t k_ddr_pll_ctrl = 0x104U;
constexpr std::uint32_t k_io_pll_ctrl = 0x108U;
constexpr std::uint32_t k_arm_clk_ctrl = 0x120U;
constexpr std::uint32_t k_uart_clk_ctrl = 0x154U;

constexpr std::uint32_t k_pynq_ps_clk_hz = 50000000U;
constexpr std::uint32_t k_default_uart_ref_hz = 100000000U;

volatile std::uint32_t& reg(std::uintptr_t base, std::uint32_t offset) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(base + offset);
}

std::uint32_t pll_hz(std::uint32_t ctrl, std::uint32_t ps_clk_hz) noexcept
{
    if ((ctrl & (1U << 4U)) != 0U)
    {
        return ps_clk_hz;
    }
    const std::uint32_t fdiv = (ctrl >> 12U) & 0x7FU;
    if (fdiv == 0U)
    {
        return 0U;
    }
    return ps_clk_hz * fdiv;
}

} // namespace

extern "C"
{
    std::uint32_t system_core_clock = 650000000U;
    std::uint32_t g_apb1_clock = k_default_uart_ref_hz;
    std::uint32_t g_apb2_clock = k_default_uart_ref_hz;
}

extern "C" void system_init()
{
    reg(k_slcr_base, k_slcr_unlock) = k_slcr_unlock_key;

    const std::uint32_t arm_pll_out = pll_hz(reg(k_slcr_base, k_arm_pll_ctrl), k_pynq_ps_clk_hz);
    const std::uint32_t arm_clk = reg(k_slcr_base, k_arm_clk_ctrl);
    const std::uint32_t arm_div = (arm_clk >> 8U) & 0x3FU;
    if (arm_pll_out > 0U && arm_div > 0U)
    {
        system_core_clock = arm_pll_out / arm_div;
    }

    const std::uint32_t uart_clk = reg(k_slcr_base, k_uart_clk_ctrl);
    const std::uint32_t src_sel = (uart_clk >> 4U) & 0x3U;
    std::uint32_t divisor = (uart_clk >> 8U) & 0x3FU;
    if (divisor == 0U)
    {
        divisor = 1U;
    }

    std::uint32_t pll_off = k_io_pll_ctrl;
    if (src_sel == 2U)
    {
        pll_off = k_arm_pll_ctrl;
    }
    else if (src_sel == 3U)
    {
        pll_off = k_ddr_pll_ctrl;
    }

    const std::uint32_t pll_out = pll_hz(reg(k_slcr_base, pll_off), k_pynq_ps_clk_hz);
    const std::uint32_t ref = (pll_out == 0U) ? k_default_uart_ref_hz : (pll_out / divisor);
    g_apb1_clock = (ref == 0U) ? k_default_uart_ref_hz : ref;
    g_apb2_clock = g_apb1_clock;

    reg(k_slcr_base, k_slcr_lock) = k_slcr_lock_key;
}
