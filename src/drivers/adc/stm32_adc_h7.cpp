// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/adc_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §25.6 / §25.8. Common block sits at master + 0x300.
constexpr std::uint32_t k_isr = 0x00U;
constexpr std::uint32_t k_cr = 0x08U;
constexpr std::uint32_t k_cfgr = 0x0CU;
constexpr std::uint32_t k_smpr1 = 0x14U;
constexpr std::uint32_t k_smpr2 = 0x18U;
constexpr std::uint32_t k_pcsel = 0x1CU;
constexpr std::uint32_t k_sqr1 = 0x30U;
constexpr std::uint32_t k_dr = 0x40U;
constexpr std::uint32_t k_ccr = 0x08U;

constexpr std::uint32_t k_isr_adrdy = 1U << 0U;
constexpr std::uint32_t k_isr_eoc = 1U << 2U;
constexpr std::uint32_t k_isr_ovr = 1U << 4U;

constexpr std::uint32_t k_cr_aden = 1U << 0U;
constexpr std::uint32_t k_cr_addis = 1U << 1U;
constexpr std::uint32_t k_cr_adstart = 1U << 2U;
constexpr std::uint32_t k_cr_boost = 1U << 8U;
constexpr std::uint32_t k_cr_advregen = 1U << 28U;
constexpr std::uint32_t k_cr_deeppwd = 1U << 29U;
constexpr std::uint32_t k_cr_adcal = 1U << 31U;

// RM0433 §25.6.4 RES for revision Y, which still converts on revision V.
constexpr std::uint32_t k_res_16 = 0U;
constexpr std::uint32_t k_res_12 = 2U;
constexpr std::uint32_t k_res_10 = 3U;
constexpr std::uint32_t k_res_8 = 4U;

// CKMODE = 10: synchronous kernel clock = HCLK/2 (RM0433 §25.7.2).
constexpr std::uint32_t k_ccr_ckmode_hclk_div2 = 2U << 16U;

[[nodiscard]] std::uint32_t resolution_field(hal::adc_resolution resolution) noexcept
{
    switch (resolution)
    {
        case hal::adc_resolution::bits10: return k_res_10;
        case hal::adc_resolution::bits8: return k_res_8;
        case hal::adc_resolution::bits6: return 0xFFU;
        case hal::adc_resolution::bits12:
        default: return k_res_12;
    }
}

} // namespace

const stm32_adc_h7_desc k_stm32h743_adc_desc{
    {0x40022000U, 0x40022100U, 0x58026000U},
    {0x40022300U, 0x40022300U, 0x58026300U},
    19U,
};

stm32_adc_h7::stm32_adc_h7(const stm32_adc_h7_desc& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_adc_h7::valid_id(hal::adc_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < 3U;
}

std::size_t stm32_adc_h7::index_of(hal::adc_id id) noexcept
{
    return static_cast<std::size_t>(id);
}

std::int32_t stm32_adc_h7::init(const hal::adc_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t res = resolution_field(config.resolution);
    if (res == 0xFFU)
    {
        // RM0433 §25.6.4 has no 6-bit encoding.
        return hal::error::k_no_sys;
    }
    (void)k_res_16;

    const std::size_t idx = index_of(config.id);
    bool acquired_now = false;
    if (m_ownership != nullptr && m_ownership->verify_owner(idx, m_owner_id) != hal::error::k_ok)
    {
        const std::int32_t acq = m_ownership->acquire(idx, m_owner_id, m_env->domain);
        if (acq != hal::error::k_ok)
        {
            return acq;
        }
        acquired_now = true;
    }

    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clock_token_adc(config.id));
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now)
        {
            [[maybe_unused]] const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        }
        return clk_rc;
    }

    const std::uintptr_t base = m_desc->bases[idx];
    m_env->bus->clear_bus_fault();
    // Leave deep-power-down, then enable the regulator before calibration (RM0433 §25.4.6).
    std::uint32_t cr = m_env->bus->read32(base, k_cr);
    cr &= ~k_cr_deeppwd;
    cr |= k_cr_advregen;
    m_env->bus->write32(base, k_cr, cr);
    // RM0433 §25.4.6: wait tADCVREG_STUP before calibration. 10 us covers the minimum.
    m_env->clock->delay_us(10U);

    m_env->bus->set_bits32(base, k_cr, k_cr_adcal);
    const std::int32_t cal_rc = core::wait_register_bits(
        *m_env->bus, base, k_cr, k_cr_adcal, 0U, *m_env->clock, 100000U, k_default_max_polls);
    if (cal_rc != hal::error::k_ok)
    {
        return cal_rc;
    }

    m_env->bus->write32(m_desc->common_bases[idx], k_ccr, k_ccr_ckmode_hclk_div2);
    m_env->bus->write32(base, k_cfgr, res << 2U);
    m_env->bus->set_bits32(base, k_cr, k_cr_boost | k_cr_aden);
    const std::int32_t ready_rc =
        core::wait_register_bits(*m_env->bus, base, k_isr, k_isr_adrdy, k_isr_adrdy, *m_env->clock,
                                 100000U, k_default_max_polls);
    if (ready_rc != hal::error::k_ok || m_env->bus->had_bus_fault())
    {
        return ready_rc == hal::error::k_ok ? hal::error::k_io : ready_rc;
    }

    m_state[idx].ready = true;
    m_state[idx].sample_time = config.sample_time;
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::deinit(hal::adc_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_env->bus->set_bits32(m_desc->bases[idx], k_cr, k_cr_addis);
    m_state[idx].ready = false;
    if (m_ownership != nullptr)
    {
        [[maybe_unused]] const std::int32_t rel = m_ownership->release(idx, m_owner_id);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                std::uint32_t timeout_loops) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || out_value == nullptr ||
        channel > m_desc->max_channel)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->bases[idx];
    const std::uint32_t smp = static_cast<std::uint32_t>(m_state[idx].sample_time) & 7U;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_pcsel, 1U << channel);
    if (channel < 10U)
    {
        m_env->bus->write32(base, k_smpr1, smp << (channel * 3U));
    }
    else
    {
        m_env->bus->write32(base, k_smpr2, smp << ((channel - 10U) * 3U));
    }
    m_env->bus->write32(base, k_sqr1, static_cast<std::uint32_t>(channel) << 6U);
    m_env->bus->write32(base, k_isr, k_isr_eoc | k_isr_ovr | k_isr_adrdy);
    m_env->bus->set_bits32(base, k_cr, k_cr_adstart);

    std::uint32_t status = 0U;
    const std::int32_t rc =
        core::wait_register_any(*m_env->bus, base, k_isr, k_isr_eoc, k_isr_ovr, *m_env->clock,
                                100000U, status, timeout_loops == 0U ? 1U : timeout_loops);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint32_t sample = m_env->bus->read32(base, k_dr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    *out_value = static_cast<std::uint16_t>(sample & 0xFFFFU);
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::dma_init(const hal::adc_dma_config&) noexcept
{
    return hal::error::k_no_sys;
}

std::int32_t stm32_adc_h7::dma_start(hal::adc_id) noexcept
{
    return hal::error::k_no_sys;
}

std::int32_t stm32_adc_h7::dma_stop(hal::adc_id) noexcept
{
    return hal::error::k_no_sys;
}

} // namespace hephaestus::drivers
