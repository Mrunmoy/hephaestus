// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/adc_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_ccr = 0x04U;
constexpr std::uint32_t k_sr = 0x00U;
constexpr std::uint32_t k_cr1 = 0x04U;
constexpr std::uint32_t k_cr2 = 0x08U;
constexpr std::uint32_t k_smpr1 = 0x0CU;
constexpr std::uint32_t k_smpr2 = 0x10U;
constexpr std::uint32_t k_sqr1 = 0x2CU;
constexpr std::uint32_t k_sqr3 = 0x34U;
constexpr std::uint32_t k_dr = 0x4CU;

constexpr std::uint32_t k_sr_eoc = 1U << 1U;
constexpr std::uint32_t k_cr1_res_shift = 24U;
constexpr std::uint32_t k_cr2_adon = 1U << 0U;
constexpr std::uint32_t k_cr2_dma = 1U << 8U;
constexpr std::uint32_t k_cr2_dds = 1U << 9U;
constexpr std::uint32_t k_cr2_align = 1U << 11U;
constexpr std::uint32_t k_cr2_extsel_shift = 24U;
constexpr std::uint32_t k_cr2_exten_shift = 28U;
constexpr std::uint32_t k_cr2_swstart = 1U << 30U;
constexpr std::uint32_t k_sqr1_l_shift = 20U;
constexpr std::uint32_t k_ccr_adcpre_shift = 16U;
constexpr std::uint32_t k_ccr_tsvrefe = 1U << 23U;
} // namespace

bool stm32_adc_v2::valid_id(hal::adc_id id) const noexcept
{
    return static_cast<std::size_t>(id) < m_desc.bases.size();
}

void stm32_adc_v2::enable_clock(hal::adc_id id) noexcept
{
    const std::size_t idx = static_cast<std::size_t>(id);
    if (m_env.clocks == nullptr || m_clock_enabled[idx])
    {
        return;
    }
    if (m_env.clocks->enable_peripheral(clock_token_adc(id)) == hal::error::k_ok)
    {
        m_clock_enabled[idx] = true;
    }
}

void stm32_adc_v2::set_sample_time(std::uintptr_t base, std::uint8_t channel,
                                   hal::adc_sample_time sample_time) noexcept
{
    const std::uint32_t sample = static_cast<std::uint32_t>(sample_time) & 0x7U;
    if (channel <= 9U)
    {
        const std::uint32_t shift = static_cast<std::uint32_t>(channel) * 3U;
        std::uint32_t smpr2 = m_env.bus->read32(base, k_smpr2);
        smpr2 &= ~(0x7U << shift);
        smpr2 |= (sample << shift);
        m_env.bus->write32(base, k_smpr2, smpr2);
        return;
    }
    const std::uint32_t shift = static_cast<std::uint32_t>(channel - 10U) * 3U;
    std::uint32_t smpr1 = m_env.bus->read32(base, k_smpr1);
    smpr1 &= ~(0x7U << shift);
    smpr1 |= (sample << shift);
    m_env.bus->write32(base, k_smpr1, smpr1);
}

std::int32_t stm32_adc_v2::init(const hal::adc_config& config) noexcept
{
    if (m_env.bus == nullptr || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    enable_clock(config.id);
    const std::size_t idx = static_cast<std::size_t>(config.id);
    const std::uintptr_t base = m_desc.bases[idx];

    m_env.bus->clear_bits32(base, k_cr2, k_cr2_adon);

    std::uint32_t cr1 = m_env.bus->read32(base, k_cr1);
    cr1 &= ~(0x3U << k_cr1_res_shift);
    cr1 |= (static_cast<std::uint32_t>(config.resolution) << k_cr1_res_shift);
    m_env.bus->write32(base, k_cr1, cr1);

    std::uint32_t cr2 = m_env.bus->read32(base, k_cr2);
    if (config.align == hal::adc_align::left)
    {
        cr2 |= k_cr2_align;
    }
    else
    {
        cr2 &= ~k_cr2_align;
    }
    cr2 |= k_cr2_adon;
    m_env.bus->write32(base, k_cr2, cr2);

    std::uint32_t ccr = m_env.bus->read32(m_desc.common_base, k_ccr);
    ccr &= ~(0x3U << k_ccr_adcpre_shift);
    ccr |= (0x1U << k_ccr_adcpre_shift) | k_ccr_tsvrefe;
    m_env.bus->write32(m_desc.common_base, k_ccr, ccr);

    m_sample_times[idx] = config.sample_time;
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_v2::dma_init(const hal::adc_dma_config& config) noexcept
{
    if (m_env.bus == nullptr || !valid_id(config.id) || config.channel > m_desc.max_channel)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    enable_clock(config.id);
    const std::size_t idx = static_cast<std::size_t>(config.id);
    const std::uintptr_t base = m_desc.bases[idx];

    m_env.bus->write32(base, k_cr2, 0U);

    std::uint32_t cr1 = m_env.bus->read32(base, k_cr1);
    cr1 &= ~(0x3U << k_cr1_res_shift);
    cr1 |= (static_cast<std::uint32_t>(config.resolution) << k_cr1_res_shift);
    m_env.bus->write32(base, k_cr1, cr1);

    std::uint32_t ccr = m_env.bus->read32(m_desc.common_base, k_ccr);
    ccr &= ~(0x3U << k_ccr_adcpre_shift);
    ccr |= (0x1U << k_ccr_adcpre_shift) | k_ccr_tsvrefe;
    m_env.bus->write32(m_desc.common_base, k_ccr, ccr);

    set_sample_time(base, config.channel, config.sample_time);
    m_sample_times[idx] = config.sample_time;

    std::uint32_t sqr1 = m_env.bus->read32(base, k_sqr1);
    sqr1 &= ~(0xFU << k_sqr1_l_shift);
    m_env.bus->write32(base, k_sqr1, sqr1);
    m_env.bus->write32(base, k_sqr3, static_cast<std::uint32_t>(config.channel));

    std::uint32_t cr2 = k_cr2_dma | k_cr2_dds | k_cr2_adon;
    if (config.align == hal::adc_align::left)
    {
        cr2 |= k_cr2_align;
    }
    cr2 |= (static_cast<std::uint32_t>(config.trigger) & 0xFU) << k_cr2_extsel_shift;
    cr2 |= (static_cast<std::uint32_t>(config.edge) & 0x3U) << k_cr2_exten_shift;
    m_env.bus->write32(base, k_cr2, cr2);
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_v2::dma_start(hal::adc_id id) noexcept
{
    if (m_env.bus == nullptr || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc.bases[static_cast<std::size_t>(id)];
    m_env.bus->set_bits32(base, k_cr2, k_cr2_dma | k_cr2_dds | k_cr2_adon);
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_v2::dma_stop(hal::adc_id id) noexcept
{
    if (m_env.bus == nullptr || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc.bases[static_cast<std::size_t>(id)];
    m_env.bus->clear_bits32(base, k_cr2, k_cr2_adon | k_cr2_dma | k_cr2_dds);
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_v2::deinit(hal::adc_id id) noexcept
{
    if (m_env.bus == nullptr || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc.bases[idx];
    m_env.bus->write32(base, k_cr2, 0U);
    if (m_env.clocks != nullptr && m_clock_enabled[idx])
    {
        [[maybe_unused]] const std::int32_t rc =
            m_env.clocks->disable_peripheral(clock_token_adc(id));
        m_clock_enabled[idx] = false;
    }
    return hal::error::k_ok;
}

std::uint32_t stm32_adc_v2::data_register(hal::adc_id id) const noexcept
{
    if (!valid_id(id))
    {
        return 0U;
    }
    return static_cast<std::uint32_t>(m_desc.bases[static_cast<std::size_t>(id)] + k_dr);
}

std::int32_t stm32_adc_v2::read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                std::uint32_t timeout_loops) noexcept
{
    if (m_env.bus == nullptr || !valid_id(id) || out_value == nullptr ||
        channel > m_desc.max_channel || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    const std::size_t idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc.bases[idx];

    set_sample_time(base, channel, m_sample_times[idx]);

    std::uint32_t sqr1 = m_env.bus->read32(base, k_sqr1);
    sqr1 &= ~(0xFU << k_sqr1_l_shift);
    m_env.bus->write32(base, k_sqr1, sqr1);
    m_env.bus->write32(base, k_sqr3, static_cast<std::uint32_t>(channel));

    m_env.bus->clear_bits32(base, k_sr, k_sr_eoc);
    m_env.bus->set_bits32(base, k_cr2, k_cr2_swstart);

    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        const std::uint32_t sr = m_env.bus->read32(base, k_sr);
        if (m_env.bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if ((sr & k_sr_eoc) != 0U)
        {
            *out_value = static_cast<std::uint16_t>(m_env.bus->read32(base, k_dr) & 0xFFFFU);
            return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
        }
    }

    return hal::error::k_timed_out;
}

} // namespace hephaestus::drivers
