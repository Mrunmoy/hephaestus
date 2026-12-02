// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 Independent Watchdog (IWDG) driver.
//
// The IWDG is clocked from the LSI oscillator (~32 kHz).  Once started,
// it cannot be stopped -- only a reset will disable it.  The application
// must periodically call watchdog_feed() to reload the down-counter
// before it reaches zero (which triggers a system reset).
//
// Timeout formula:
//   timeout_ms = (prescaler_divider * reload_value) / 32   (approx)

#include "hephaestus/hal/watchdog.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_iwdg_base = 0x40003000;

// Register offsets
constexpr std::uint32_t k_iwdg_kr = 0x00;  // Key register
constexpr std::uint32_t k_iwdg_pr = 0x04;  // Prescaler register
constexpr std::uint32_t k_iwdg_rlr = 0x08; // Reload register
constexpr std::uint32_t k_iwdg_sr = 0x0C;  // Status register

// Key values
constexpr std::uint32_t k_key_unlock = 0x5555; // Enable write to PR/RLR
constexpr std::uint32_t k_key_reload = 0xAAAA; // Reload counter
constexpr std::uint32_t k_key_start = 0xCCCC;  // Start watchdog

// Status register bits
constexpr std::uint32_t k_sr_pvu = (1U << 0); // Prescaler value update
constexpr std::uint32_t k_sr_rvu = (1U << 1); // Reload value update

volatile std::uint32_t& reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_iwdg_base + offset);
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── control ──────────────────────────────────────────────────
void watchdog_init(const watchdog_config& config)
{
    // Unlock write access to prescaler and reload registers
    reg(k_iwdg_kr) = k_key_unlock;

    // Wait until prescaler register is writable
    while ((reg(k_iwdg_sr) & k_sr_pvu) != 0)
    {
    }

    // Set prescaler
    reg(k_iwdg_pr) = static_cast<std::uint32_t>(config.prescaler);

    // Wait until reload register is writable
    while ((reg(k_iwdg_sr) & k_sr_rvu) != 0)
    {
    }

    // Set reload value (12-bit, mask to be safe)
    reg(k_iwdg_rlr) = config.reload_value & 0x0FFF;

    // Reload the counter and start the watchdog
    reg(k_iwdg_kr) = k_key_reload;
    reg(k_iwdg_kr) = k_key_start;
}

void watchdog_feed()
{
    reg(k_iwdg_kr) = k_key_reload;
}
} // namespace hal
} // namespace hephaestus
