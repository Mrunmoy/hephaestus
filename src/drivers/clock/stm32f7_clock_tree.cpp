// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/stm32f7_clock_tree.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── RCC (RM0385 §5.3) ────────────────────────────────────────
constexpr std::uint32_t k_rcc_cr = 0x00U;
constexpr std::uint32_t k_rcc_pllcfgr = 0x04U;
constexpr std::uint32_t k_rcc_cfgr = 0x08U;
constexpr std::uint32_t k_rcc_apb1enr = 0x40U;

constexpr std::uint32_t k_cr_hsion = 1U << 0U;
constexpr std::uint32_t k_cr_hsirdy = 1U << 1U;
constexpr std::uint32_t k_cr_hseon = 1U << 16U;
constexpr std::uint32_t k_cr_hserdy = 1U << 17U;
constexpr std::uint32_t k_cr_hsebyp = 1U << 18U;
constexpr std::uint32_t k_cr_pllon = 1U << 24U;
constexpr std::uint32_t k_cr_pllrdy = 1U << 25U;

constexpr std::uint32_t k_cfgr_sw_mask = 0x3U;
constexpr std::uint32_t k_cfgr_sw_hsi = 0x0U;
constexpr std::uint32_t k_cfgr_sw_pll = 0x2U;
constexpr std::uint32_t k_cfgr_sws_mask = 0x3U << 2U;
constexpr std::uint32_t k_cfgr_sws_hsi = 0x0U << 2U;
constexpr std::uint32_t k_cfgr_sws_pll = 0x2U << 2U;
constexpr std::uint32_t k_cfgr_prescaler_mask = (0xFU << 4U) | (0x7U << 10U) | (0x7U << 13U);

constexpr std::uint32_t k_apb1enr_pwren = 1U << 28U;

// ── PWR (RM0385 §4.4) ────────────────────────────────────────
constexpr std::uint32_t k_pwr_cr1 = 0x00U;
constexpr std::uint32_t k_pwr_csr1 = 0x04U;
constexpr std::uint32_t k_pwr_cr1_vos_mask = 0x3U << 14U;
constexpr std::uint32_t k_pwr_cr1_vos_scale1 = 0x3U << 14U;
constexpr std::uint32_t k_pwr_cr1_oden = 1U << 16U;
constexpr std::uint32_t k_pwr_cr1_odswen = 1U << 17U;
constexpr std::uint32_t k_pwr_csr1_odrdy = 1U << 16U;
constexpr std::uint32_t k_pwr_csr1_odswrdy = 1U << 17U;

// ── FLASH (RM0385 §3.7.1) ────────────────────────────────────
constexpr std::uint32_t k_flash_acr = 0x00U;
constexpr std::uint32_t k_acr_latency_mask = 0xFU;
constexpr std::uint32_t k_acr_prften = 1U << 8U;
constexpr std::uint32_t k_acr_arten = 1U << 9U;

constexpr std::uint32_t k_wait_state_step_hz = 30000000U;

[[nodiscard]] bool encode_ahb(std::uint16_t div, std::uint32_t& out) noexcept
{
    switch (div)
    {
        case 1U: out = 0x0U; return true;
        case 2U: out = 0x8U; return true;
        case 4U: out = 0x9U; return true;
        case 8U: out = 0xAU; return true;
        case 16U: out = 0xBU; return true;
        case 64U: out = 0xCU; return true;
        case 128U: out = 0xDU; return true;
        case 256U: out = 0xEU; return true;
        case 512U: out = 0xFU; return true;
        default: return false;
    }
}

[[nodiscard]] bool encode_apb(std::uint8_t div, std::uint32_t& out) noexcept
{
    switch (div)
    {
        case 1U: out = 0x0U; return true;
        case 2U: out = 0x4U; return true;
        case 4U: out = 0x5U; return true;
        case 8U: out = 0x6U; return true;
        case 16U: out = 0x7U; return true;
        default: return false;
    }
}

[[nodiscard]] std::uint32_t timer_clock(std::uint32_t pclk, std::uint8_t apb_div) noexcept
{
    // RM0385 §5.2: with TIMPRE = 0, timers run at PCLK when the APB prescaler is 1, else 2*PCLK.
    return (apb_div == 1U) ? pclk : (pclk * 2U);
}

} // namespace

std::int32_t stm32f7_solve_clock_tree(const stm32f7_clock_config& config,
                                      stm32f7_clock_plan& out) noexcept
{
    out = stm32f7_clock_plan{};
    const std::uint32_t input_hz =
        (config.source == stm32f7_pll_source::hsi) ? k_stm32f7_hsi_hz : config.hse_hz;
    // DS10916 Table 37/38: HSE crystal 4..26 MHz, external clock up to 50 MHz.
    const std::uint32_t hse_max = config.hse_bypass ? 50000000U : 26000000U;
    if (config.source == stm32f7_pll_source::hse &&
        (config.hse_hz < 1000000U || config.hse_hz > hse_max))
    {
        return hal::error::k_invalid;
    }
    if (config.source != stm32f7_pll_source::hse && config.source != stm32f7_pll_source::hsi)
    {
        return hal::error::k_invalid;
    }
    if (config.pllm < 2U || config.pllm > 63U || config.plln < 50U || config.plln > 432U ||
        config.pllq < 2U || config.pllq > 15U)
    {
        return hal::error::k_invalid;
    }
    if (config.pllp != 2U && config.pllp != 4U && config.pllp != 6U && config.pllp != 8U)
    {
        return hal::error::k_invalid;
    }

    // RM0385 §5.3.2: VCO input 0.95..2.10 MHz (2 MHz recommended), VCO output 100..432 MHz.
    const std::uint32_t vco_in = input_hz / config.pllm;
    if ((input_hz % config.pllm) != 0U || vco_in < 950000U || vco_in > 2100000U)
    {
        return hal::error::k_invalid;
    }
    const std::uint64_t vco = static_cast<std::uint64_t>(vco_in) * config.plln;
    if (vco < 100000000ULL || vco > 432000000ULL)
    {
        return hal::error::k_invalid;
    }
    const auto vco_hz = static_cast<std::uint32_t>(vco);
    const std::uint32_t sysclk = vco_hz / config.pllp;

    std::uint32_t hpre = 0U;
    std::uint32_t ppre1 = 0U;
    std::uint32_t ppre2 = 0U;
    if (!encode_ahb(config.ahb_div, hpre) || !encode_apb(config.apb1_div, ppre1) ||
        !encode_apb(config.apb2_div, ppre2))
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t hclk = sysclk / config.ahb_div;
    const std::uint32_t pclk1 = hclk / config.apb1_div;
    const std::uint32_t pclk2 = hclk / config.apb2_div;
    if (sysclk > k_stm32f7_max_sysclk_hz || pclk1 > k_stm32f7_max_pclk1_hz ||
        pclk2 > k_stm32f7_max_pclk2_hz)
    {
        return hal::error::k_invalid;
    }
    const bool needs_od = hclk > k_stm32f7_max_sysclk_no_od_hz;
    if (needs_od && !config.enable_overdrive)
    {
        return hal::error::k_invalid;
    }

    // RM0385 Table 5, VDD 2.7..3.6 V: 0 WS up to 30 MHz, then one WS per 30 MHz, 7 WS at 216.
    const auto latency = static_cast<std::uint8_t>((hclk - 1U) / k_wait_state_step_hz);

    out.sysclk_hz = sysclk;
    out.hclk_hz = hclk;
    out.pclk1_hz = pclk1;
    out.pclk2_hz = pclk2;
    out.tim1_hz = timer_clock(pclk1, config.apb1_div);
    out.tim2_hz = timer_clock(pclk2, config.apb2_div);
    out.pll48_hz = vco_hz / config.pllq;
    out.vco_hz = vco_hz;
    out.flash_latency = latency;
    out.needs_overdrive = needs_od;
    out.pllcfgr = static_cast<std::uint32_t>(config.pllm) |
                  (static_cast<std::uint32_t>(config.plln) << 6U) |
                  ((static_cast<std::uint32_t>(config.pllp / 2U) - 1U) << 16U) |
                  ((config.source == stm32f7_pll_source::hse) ? (1U << 22U) : 0U) |
                  (static_cast<std::uint32_t>(config.pllq) << 24U);
    out.cfgr_prescalers = (hpre << 4U) | (ppre1 << 10U) | (ppre2 << 13U);
    out.flash_acr = static_cast<std::uint32_t>(latency) |
                    (config.enable_art ? (k_acr_prften | k_acr_arten) : 0U);
    return hal::error::k_ok;
}

std::int32_t stm32f7_apply_clock_tree(core::mmio_bus& bus, core::monotonic_clock& clock,
                                      core::execution_domain domain,
                                      const stm32f7_clock_config& config, stm32f7_clock_plan& out,
                                      const stm32f7_clock_regs& regs, std::uint64_t timeout_us,
                                      std::uint32_t max_polls) noexcept
{
    if (domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    stm32f7_clock_plan plan{};
    const std::int32_t solve_rc = stm32f7_solve_clock_tree(config, plan);
    if (solve_rc != hal::error::k_ok)
    {
        return solve_rc;
    }

    bus.clear_bus_fault();

    // Leave the PLL before reprogramming it: PLLCFGR is ignored while PLLON = 1 (RM0385 §5.3.2).
    if ((bus.read32(regs.rcc_base, k_rcc_cfgr) & k_cfgr_sws_mask) != k_cfgr_sws_hsi)
    {
        bus.set_bits32(regs.rcc_base, k_rcc_cr, k_cr_hsion);
        const std::int32_t hsi_rc = core::wait_register_bits(
            bus, regs.rcc_base, k_rcc_cr, k_cr_hsirdy, k_cr_hsirdy, clock, timeout_us, max_polls);
        if (hsi_rc != hal::error::k_ok)
        {
            return hsi_rc;
        }
        bus.modify32(regs.rcc_base, k_rcc_cfgr, k_cfgr_sw_mask, k_cfgr_sw_hsi);
        const std::int32_t sws_rc =
            core::wait_register_bits(bus, regs.rcc_base, k_rcc_cfgr, k_cfgr_sws_mask,
                                     k_cfgr_sws_hsi, clock, timeout_us, max_polls);
        if (sws_rc != hal::error::k_ok)
        {
            return sws_rc;
        }
    }
    if ((bus.read32(regs.rcc_base, k_rcc_cr) & k_cr_pllon) != 0U)
    {
        bus.clear_bits32(regs.rcc_base, k_rcc_cr, k_cr_pllon);
        const std::int32_t off_rc = core::wait_register_bits(
            bus, regs.rcc_base, k_rcc_cr, k_cr_pllrdy, 0U, clock, timeout_us, max_polls);
        if (off_rc != hal::error::k_ok)
        {
            return off_rc;
        }
    }

    // RM0385 §5.2.12: wait two peripheral clock cycles after PWREN before touching PWR. The
    // read-back of RCC_APB1ENR provides that delay.
    bus.set_bits32(regs.rcc_base, k_rcc_apb1enr, k_apb1enr_pwren);
    bus.read_discard32(regs.rcc_base, k_rcc_apb1enr);
    bus.modify32(regs.pwr_base, k_pwr_cr1, k_pwr_cr1_vos_mask, k_pwr_cr1_vos_scale1);

    if (config.source == stm32f7_pll_source::hse)
    {
        if ((bus.read32(regs.rcc_base, k_rcc_cr) & k_cr_hserdy) == 0U)
        {
            // HSEBYP is writable only while HSEON = 0.
            bus.clear_bits32(regs.rcc_base, k_rcc_cr, k_cr_hseon);
            if (config.hse_bypass)
            {
                bus.set_bits32(regs.rcc_base, k_rcc_cr, k_cr_hsebyp);
            }
            else
            {
                bus.clear_bits32(regs.rcc_base, k_rcc_cr, k_cr_hsebyp);
            }
            bus.set_bits32(regs.rcc_base, k_rcc_cr, k_cr_hseon);
            const std::int32_t hse_rc =
                core::wait_register_bits(bus, regs.rcc_base, k_rcc_cr, k_cr_hserdy, k_cr_hserdy,
                                         clock, timeout_us, max_polls);
            if (hse_rc != hal::error::k_ok)
            {
                bus.clear_bits32(regs.rcc_base, k_rcc_cr, k_cr_hseon);
                return hse_rc;
            }
        }
    }

    bus.write32(regs.rcc_base, k_rcc_pllcfgr, plan.pllcfgr);
    bus.set_bits32(regs.rcc_base, k_rcc_cr, k_cr_pllon);
    const std::int32_t pll_rc = core::wait_register_bits(bus, regs.rcc_base, k_rcc_cr, k_cr_pllrdy,
                                                         k_cr_pllrdy, clock, timeout_us, max_polls);
    if (pll_rc != hal::error::k_ok)
    {
        bus.clear_bits32(regs.rcc_base, k_rcc_cr, k_cr_pllon);
        return pll_rc;
    }

    // RM0385 §4.4.1: over-drive is entered with the PLL locked and before SYSCLK exceeds 180 MHz.
    if (plan.needs_overdrive)
    {
        bus.set_bits32(regs.pwr_base, k_pwr_cr1, k_pwr_cr1_oden);
        const std::int32_t od_rc =
            core::wait_register_bits(bus, regs.pwr_base, k_pwr_csr1, k_pwr_csr1_odrdy,
                                     k_pwr_csr1_odrdy, clock, timeout_us, max_polls);
        if (od_rc != hal::error::k_ok)
        {
            return od_rc;
        }
        bus.set_bits32(regs.pwr_base, k_pwr_cr1, k_pwr_cr1_odswen);
        const std::int32_t sw_rc =
            core::wait_register_bits(bus, regs.pwr_base, k_pwr_csr1, k_pwr_csr1_odswrdy,
                                     k_pwr_csr1_odswrdy, clock, timeout_us, max_polls);
        if (sw_rc != hal::error::k_ok)
        {
            return sw_rc;
        }
    }

    // RM0385 §3.3.3: raise latency before raising HCLK, and confirm it by reading FLASH_ACR.
    const std::uint32_t old_acr = bus.read32(regs.flash_base, k_flash_acr);
    const std::uint32_t old_latency = old_acr & k_acr_latency_mask;
    const bool raise_first = plan.flash_latency >= old_latency;
    if (raise_first)
    {
        bus.write32(regs.flash_base, k_flash_acr, plan.flash_acr);
        if ((bus.read32(regs.flash_base, k_flash_acr) & k_acr_latency_mask) != plan.flash_latency)
        {
            return hal::error::k_io;
        }
    }

    bus.modify32(regs.rcc_base, k_rcc_cfgr, k_cfgr_prescaler_mask, plan.cfgr_prescalers);
    bus.modify32(regs.rcc_base, k_rcc_cfgr, k_cfgr_sw_mask, k_cfgr_sw_pll);
    const std::int32_t switch_rc =
        core::wait_register_bits(bus, regs.rcc_base, k_rcc_cfgr, k_cfgr_sws_mask, k_cfgr_sws_pll,
                                 clock, timeout_us, max_polls);
    if (switch_rc != hal::error::k_ok)
    {
        return switch_rc;
    }

    if (!raise_first)
    {
        bus.write32(regs.flash_base, k_flash_acr, plan.flash_acr);
        if ((bus.read32(regs.flash_base, k_flash_acr) & k_acr_latency_mask) != plan.flash_latency)
        {
            return hal::error::k_io;
        }
    }

    if (bus.had_bus_fault())
    {
        return hal::error::k_io;
    }
    out = plan;
    return hal::error::k_ok;
}

} // namespace hephaestus::drivers
