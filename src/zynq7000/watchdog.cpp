// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 System Watchdog Timer (SWDT) driver.
//
// Register-level driver for the PS SWDT at 0xF8005000 (UG585 Ch. 8.4).
// Maps the shared watchdog_config API onto CONTROL.CRV / CLKSEL and MODE
// WDEN|RSTEN. Clock source is CPU_1x via slcr.WDT_CLK_SEL.

#include "hephaestus/hal/watchdog.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_swdt_base = 0xF8005000;
constexpr std::uint32_t k_mode = 0x00;
constexpr std::uint32_t k_control = 0x04;
constexpr std::uint32_t k_restart = 0x08;

constexpr std::uint32_t k_slcr_base = 0xF8000000;
constexpr std::uint32_t k_slcr_unlock = 0x008;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0D;
constexpr std::uint32_t k_wdt_clk_sel = 0x304;

constexpr std::uint32_t k_zkey = 0xABCu << 12;
constexpr std::uint32_t k_ckey = 0x248u << 14;
constexpr std::uint32_t k_restart_key = 0x1999u;

// MODE: keep IRQLN=11 (32 pclk) and reserved[6:4]=0x4 from reset value.
constexpr std::uint32_t k_mode_irqln = 0x3u << 7;
constexpr std::uint32_t k_mode_rstln = 0x4u << 4;
constexpr std::uint32_t k_mode_wden = 1u << 0;
constexpr std::uint32_t k_mode_rsten = 1u << 1;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint32_t map_clk_sel(::hephaestus::hal::watchdog_prescaler prescaler)
{
    switch (prescaler)
    {
        case ::hephaestus::hal::watchdog_prescaler::div4:
        case ::hephaestus::hal::watchdog_prescaler::div8: return 0u; // /8
        case ::hephaestus::hal::watchdog_prescaler::div16:
        case ::hephaestus::hal::watchdog_prescaler::div32:
        case ::hephaestus::hal::watchdog_prescaler::div64: return 1u;  // /64
        case ::hephaestus::hal::watchdog_prescaler::div128: return 2u; // /512
        case ::hephaestus::hal::watchdog_prescaler::div256:
        default: return 3u; // /4096
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── control ──────────────────────────────────────────────────
void watchdog_init(const watchdog_config& config)
{
    // Disable watchdog before changing clock / reload (UG585 enable sequence).
    reg(k_swdt_base + k_mode) = k_zkey;

    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    reg(k_slcr_base + k_wdt_clk_sel) = 0; // CPU_1x

    const std::uint32_t crv = static_cast<std::uint32_t>(config.reload_value) & 0xFFFu;
    const std::uint32_t clksel = map_clk_sel(config.prescaler);
    reg(k_swdt_base + k_control) = k_ckey | (crv << 2) | clksel;

    reg(k_swdt_base + k_mode) = k_zkey | k_mode_irqln | k_mode_rstln | k_mode_rsten | k_mode_wden;

    reg(k_swdt_base + k_restart) = k_restart_key;
}

void watchdog_feed()
{
    reg(k_swdt_base + k_restart) = k_restart_key;
}
} // namespace hal
} // namespace hephaestus
