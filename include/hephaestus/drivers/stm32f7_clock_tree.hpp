// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file stm32f7_clock_tree.hpp
/// @brief STM32F74x/F75x clock-tree solver and bounded PLL, over-drive, and flash-latency
///        bring-up (RM0385 §4.4.1, §5.2, §5.3; DS10916 §6.3.1).

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Main PLL input.
enum class stm32f7_pll_source : std::uint8_t
{
    hsi = 0U, ///< 16 MHz internal RC.
    hse = 1U  ///< External crystal or, with @ref stm32f7_clock_config::hse_bypass, a clock input.
};

/// @brief Requested clock tree. Values are register divisors, not encoded fields.
struct stm32f7_clock_config
{
    stm32f7_pll_source source{stm32f7_pll_source::hse};
    std::uint32_t hse_hz{8000000U};
    /// NUCLEO-F746ZG feeds HSE from the ST-LINK MCO (UM1974 §6.7.1), so bypass is set.
    bool hse_bypass{true};
    std::uint8_t pllm{4U};       ///< 2..63. VCO input must be 0.95..2.10 MHz.
    std::uint16_t plln{216U};    ///< 50..432. VCO output must be 100..432 MHz.
    std::uint8_t pllp{2U};       ///< 2, 4, 6, or 8.
    std::uint8_t pllq{9U};       ///< 2..15. PLL48CLK for OTG FS, RNG, and SDMMC.
    std::uint16_t ahb_div{1U};   ///< 1, 2, 4, 8, 16, 64, 128, 256, 512.
    std::uint8_t apb1_div{4U};   ///< 1, 2, 4, 8, 16. PCLK1 <= 54 MHz.
    std::uint8_t apb2_div{2U};   ///< 1, 2, 4, 8, 16. PCLK2 <= 108 MHz.
    bool enable_overdrive{true}; ///< Required above 180 MHz (DS10916 Table 17).
    bool enable_art{true};       ///< FLASH_ACR.ARTEN and PRFTEN.
};

/// @brief Frequencies and register encodings produced by @ref stm32f7_solve_clock_tree.
struct stm32f7_clock_plan
{
    std::uint32_t sysclk_hz{0U};
    std::uint32_t hclk_hz{0U};
    std::uint32_t pclk1_hz{0U};
    std::uint32_t pclk2_hz{0U};
    std::uint32_t tim1_hz{0U}; ///< APB1 timer kernel clock (TIMPRE = 0).
    std::uint32_t tim2_hz{0U}; ///< APB2 timer kernel clock (TIMPRE = 0).
    std::uint32_t pll48_hz{0U};
    std::uint32_t vco_hz{0U};
    std::uint8_t flash_latency{0U};
    bool needs_overdrive{false};
    std::uint32_t pllcfgr{0U};
    std::uint32_t cfgr_prescalers{0U};
    std::uint32_t flash_acr{0U};
};

inline constexpr std::uint32_t k_stm32f7_hsi_hz = 16000000U;
inline constexpr std::uint32_t k_stm32f7_max_sysclk_hz = 216000000U;
inline constexpr std::uint32_t k_stm32f7_max_sysclk_no_od_hz = 180000000U;
inline constexpr std::uint32_t k_stm32f7_max_pclk1_hz = 54000000U;
inline constexpr std::uint32_t k_stm32f7_max_pclk2_hz = 108000000U;

/// @brief Validate @p config and compute frequencies, flash wait states, and register values.
/// Flash latency follows RM0385 Table 5 for VDD 2.7..3.6 V (one wait state per 30 MHz).
/// @return k_ok, or k_invalid for an out-of-range divisor, VCO, bus limit, or a SYSCLK above
///         180 MHz without over-drive.
[[nodiscard]] std::int32_t stm32f7_solve_clock_tree(const stm32f7_clock_config& config,
                                                    stm32f7_clock_plan& out) noexcept;

/// @brief Register blocks touched by @ref stm32f7_apply_clock_tree.
struct stm32f7_clock_regs
{
    std::uintptr_t rcc_base{0x40023800U};
    std::uintptr_t pwr_base{0x40007000U};
    std::uintptr_t flash_base{0x40023C00U};
};

/// @brief Switch SYSCLK to the PLL described by @p config (RM0385 §4.4.1 over-drive entry,
///        §3.3.3 latency ordering, §5.3.3 SW/SWS).
///
/// Order: move SYSCLK to HSI if needed, stop a running PLL, PWREN, VOS scale 1, oscillator,
/// PLLCFGR, PLL lock, over-drive (ODEN/ODRDY, ODSWEN/ODSWRDY), raise flash latency and read it
/// back, bus prescalers, SW = PLL, wait SWS = PLL. Every wait is bounded by @p timeout_us on
/// @p clock and @p max_polls and returns k_timed_out. The state left behind depends on where it
/// stopped:
/// - HSI never ready: SYSCLK unchanged.
/// - SWS never reports HSI: SW = HSI is requested; SYSCLK may still be on the old source.
/// - PLL never stops, or HSE never ready: SYSCLK on HSI (HSE is switched off again).
/// - PLL never locks: SYSCLK on HSI, PLL switched off again.
/// - ODRDY or ODSWRDY never set: SYSCLK on HSI, PLL locked and running, PWR_CR1.ODEN (and for
///   ODSWRDY also ODSWEN) left set; over-drive is not active until ODSWRDY.
/// - SWS never reports PLL: SW = PLL requested with the new latency and prescalers programmed.
/// A flash latency that does not read back returns k_io at the same point.
/// @return k_ok, k_invalid, k_perm (user-space domain), k_timed_out, or k_io.
[[nodiscard]] std::int32_t
stm32f7_apply_clock_tree(core::mmio_bus& bus, core::monotonic_clock& clock,
                         core::execution_domain domain, const stm32f7_clock_config& config,
                         stm32f7_clock_plan& out, const stm32f7_clock_regs& regs = {},
                         std::uint64_t timeout_us = 100000U,
                         std::uint32_t max_polls = 1000000U) noexcept;

} // namespace hephaestus::drivers
