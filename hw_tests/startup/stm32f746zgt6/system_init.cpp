// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F746ZGT6 (NUCLEO-F746ZG) start-up: FPU, vector table, L1 caches, and the 216 MHz clock
// tree through drivers::stm32f7_apply_clock_tree. Without a running HSE (for example no ST-LINK
// MCO) the bounded bring-up fails and the CPU stays on the 16 MHz HSI.

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/drivers/stm32f7_clock_tree.hpp"
#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

extern "C" std::uint32_t g_vector_table[];

namespace
{

constexpr std::uintptr_t k_cpacr = 0xE000ED88U;
constexpr std::uintptr_t k_scb_vtor = 0xE000ED08U;
constexpr std::uintptr_t k_scb_ccr = 0xE000ED14U;
constexpr std::uintptr_t k_scb_ccsidr = 0xE000ED80U;
constexpr std::uintptr_t k_scb_csselr = 0xE000ED84U;
constexpr std::uintptr_t k_iciallu = 0xE000EF50U;
constexpr std::uintptr_t k_dcisw = 0xE000EF60U;
constexpr std::uint32_t k_ccr_dc = 1U << 16U;
constexpr std::uint32_t k_ccr_ic = 1U << 17U;

/// D-cache on: the qualification suites exercise the drivers' clean/invalidate paths.
constexpr bool k_enable_dcache = true;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void barriers() noexcept
{
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
}

void enable_caches() noexcept
{
    // PM0253 §4.8.3: invalidate before enabling, never clean (contents are undefined at reset).
    reg(k_iciallu) = 0U;
    barriers();
    reg(k_scb_ccr) |= k_ccr_ic;
    barriers();
    if (!k_enable_dcache)
    {
        return;
    }
    reg(k_scb_csselr) = 0U; // Level 1 data cache.
    barriers();
    const std::uint32_t ccsidr = reg(k_scb_ccsidr);
    const std::uint32_t sets = ((ccsidr >> 13U) & 0x7FFFU) + 1U;
    const std::uint32_t ways = ((ccsidr >> 3U) & 0x3FFU) + 1U;
    for (std::uint32_t set = 0U; set < sets; ++set)
    {
        for (std::uint32_t way = 0U; way < ways; ++way)
        {
            // 32-byte lines (set field at bit 5) and 4 ways (way field at bits 31:30).
            reg(k_dcisw) = (way << 30U) | (set << 5U);
        }
    }
    barriers();
    reg(k_scb_ccr) |= k_ccr_dc;
    barriers();
}

/// Busy-count clock used only before the HAL clock exists: one call is treated as 1 us, so the
/// bounded waits end after at most timeout_us polls.
class startup_clock final : public hephaestus::core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        return ++m_ticks;
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        m_ticks += us;
    }

private:
    std::uint64_t m_ticks{0U};
};

} // namespace

extern "C"
{
    std::uint32_t system_core_clock = hephaestus::drivers::k_stm32f7_hsi_hz;
    std::uint32_t g_apb1_clock = hephaestus::drivers::k_stm32f7_hsi_hz;
    std::uint32_t g_apb2_clock = hephaestus::drivers::k_stm32f7_hsi_hz;
}

extern "C" void system_init()
{
    // reset_handler already enabled CP10/CP11; repeat it for images that enter elsewhere.
    reg(k_cpacr) |= (0xFU << 20U);
    // The same image runs from flash or loaded into SRAM by the debugger.
    reg(k_scb_vtor) = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_vector_table));
    barriers();

    hephaestus::core::direct_mmio_bus bus{};
    startup_clock clock{};
    hephaestus::drivers::stm32f7_clock_plan plan{};
    const std::int32_t rc = hephaestus::drivers::stm32f7_apply_clock_tree(
        bus, clock, hephaestus::core::execution_domain::bare_metal,
        hephaestus::drivers::stm32f7_clock_config{}, plan, {}, 200000U, 200000U);
    if (rc == hephaestus::hal::error::k_ok)
    {
        system_core_clock = plan.hclk_hz;
        g_apb1_clock = plan.pclk1_hz;
        g_apb2_clock = plan.pclk2_hz;
    }
    enable_caches();
}
