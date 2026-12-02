// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"

#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_adc1_base = 0x40012000;
constexpr std::uint32_t k_adc2_base = 0x40012100;
constexpr std::uint32_t k_adc3_base = 0x40012200;
constexpr std::uint32_t k_adc_count = 3;
constexpr std::uint8_t k_max_channel = 18;

// ADC common registers (shared across ADC1/2/3).
constexpr std::uint32_t k_adc_common_base = 0x40012300;
constexpr std::uint32_t k_ccr = 0x04;

// Register offsets.
constexpr std::uint32_t k_sr = 0x00;
constexpr std::uint32_t k_cr1 = 0x04;
constexpr std::uint32_t k_cr2 = 0x08;
constexpr std::uint32_t k_smpr1 = 0x0C;
constexpr std::uint32_t k_smpr2 = 0x10;
constexpr std::uint32_t k_sqr1 = 0x2C;
constexpr std::uint32_t k_sqr3 = 0x34;
constexpr std::uint32_t k_dr = 0x4C;

// Bit positions.
constexpr std::uint32_t k_sr_eoc = 1;
constexpr std::uint32_t k_cr1_res = 24; // [25:24]
constexpr std::uint32_t k_cr2_adon = 0;
constexpr std::uint32_t k_cr2_cont = 1;
constexpr std::uint32_t k_cr2_dma = 8;
constexpr std::uint32_t k_cr2_dds = 9;
constexpr std::uint32_t k_cr2_align = 11;
constexpr std::uint32_t k_cr2_exten = 28; // [29:28]
constexpr std::uint32_t k_cr2_extsel = 24; // [27:24]
constexpr std::uint32_t k_cr2_swstart = 30;
constexpr std::uint32_t k_sqr1_l = 20;     // [23:20]
constexpr std::uint32_t k_ccr_adcpre = 16; // [17:16]
constexpr std::uint32_t k_ccr_tsvrefe = 23;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool is_valid_adc_id(::hephaestus::hal::adc_id id)
{
    return static_cast<std::uint8_t>(id) < k_adc_count;
}

std::uint32_t adc_base(::hephaestus::hal::adc_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::adc_id::adc1: return k_adc1_base;
        case ::hephaestus::hal::adc_id::adc2: return k_adc2_base;
        case ::hephaestus::hal::adc_id::adc3: return k_adc3_base;
        default: return k_adc1_base;
    }
}

void set_sample_time(std::uint32_t base, std::uint8_t channel,
                     ::hephaestus::hal::adc_sample_time sample_time)
{
    std::uint32_t sample = static_cast<std::uint32_t>(sample_time) & 0x7U;
    if (channel <= 9U)
    {
        std::uint32_t shift = static_cast<std::uint32_t>(channel) * 3U;
        std::uint32_t smpr2 = reg(base + k_smpr2);
        smpr2 &= ~(0x7U << shift);
        smpr2 |= (sample << shift);
        reg(base + k_smpr2) = smpr2;
        return;
    }

    std::uint32_t shift = static_cast<std::uint32_t>(channel - 10U) * 3U;
    std::uint32_t smpr1 = reg(base + k_smpr1);
    smpr1 &= ~(0x7U << shift);
    smpr1 |= (sample << shift);
    reg(base + k_smpr1) = smpr1;
}

::hephaestus::hal::adc_sample_time s_sample_time[3] = {
    ::hephaestus::hal::adc_sample_time::cycles84,
    ::hephaestus::hal::adc_sample_time::cycles84,
    ::hephaestus::hal::adc_sample_time::cycles84,
};
} // namespace

namespace hephaestus
{
namespace hal
{
// ── init ─────────────────────────────────────────────────────
void adc_init(const adc_config& config)
{
    if (!is_valid_adc_id(config.id))
    {
        return;
    }

    rcc_enable_adc_clock(config.id);
    std::uint32_t base = adc_base(config.id);

    // Disable ADC before configuration.
    reg(base + k_cr2) &= ~(1U << k_cr2_adon);

    // Resolution.
    std::uint32_t cr1 = reg(base + k_cr1);
    cr1 &= ~(0x3U << k_cr1_res);
    cr1 |= (static_cast<std::uint32_t>(config.resolution) << k_cr1_res);
    reg(base + k_cr1) = cr1;

    // Alignment.
    std::uint32_t cr2 = reg(base + k_cr2);
    if (config.align == adc_align::left)
    {
        cr2 |= (1U << k_cr2_align);
    }
    else
    {
        cr2 &= ~(1U << k_cr2_align);
    }

    // Software trigger path for regular conversions.
    cr2 |= (1U << k_cr2_adon);
    reg(base + k_cr2) = cr2;

    // Common prescaler: PCLK2/4 for conservative timing.
    std::uint32_t ccr = reg(k_adc_common_base + k_ccr);
    ccr &= ~(0x3U << k_ccr_adcpre);
    ccr |= (0x1U << k_ccr_adcpre);
    ccr |= (1U << k_ccr_tsvrefe); // Enable temperature sensor and VREFINT channels.
    reg(k_adc_common_base + k_ccr) = ccr;

    s_sample_time[static_cast<std::uint8_t>(config.id)] = config.sample_time;
}

void adc_dma_init(const adc_dma_config& config)
{
    if (!is_valid_adc_id(config.id) || config.channel > k_max_channel)
    {
        return;
    }

    rcc_enable_adc_clock(config.id);
    std::uint32_t base = adc_base(config.id);

    // Disable before reconfiguration (RM0090 §13.3.1).
    reg(base + k_cr2) = 0;

    std::uint32_t cr1 = reg(base + k_cr1);
    cr1 &= ~(0x3U << k_cr1_res);
    cr1 |= (static_cast<std::uint32_t>(config.resolution) << k_cr1_res);
    reg(base + k_cr1) = cr1;

    // Common prescaler PCLK2/4; keep TSVREFE for VREFINT/temp.
    std::uint32_t ccr = reg(k_adc_common_base + k_ccr);
    ccr &= ~(0x3U << k_ccr_adcpre);
    ccr |= (0x1U << k_ccr_adcpre);
    ccr |= (1U << k_ccr_tsvrefe);
    reg(k_adc_common_base + k_ccr) = ccr;

    set_sample_time(base, config.channel, config.sample_time);
    s_sample_time[static_cast<std::uint8_t>(config.id)] = config.sample_time;

    // One regular conversion (SQR1.L = 0).
    std::uint32_t sqr1 = reg(base + k_sqr1);
    sqr1 &= ~(0xFU << k_sqr1_l);
    reg(base + k_sqr1) = sqr1;
    reg(base + k_sqr3) = static_cast<std::uint32_t>(config.channel);

    // CR2: align, DMA+DDS (continuous circular DMA, RM0090 §13.8.1), EXTSEL/EXTEN, ADON.
    // CONT left clear: each timer TRGO starts one conversion.
    std::uint32_t cr2 = 0;
    if (config.align == adc_align::left)
    {
        cr2 |= (1U << k_cr2_align);
    }
    cr2 |= (1U << k_cr2_dma) | (1U << k_cr2_dds);
    cr2 |= (static_cast<std::uint32_t>(config.trigger) & 0xFU) << k_cr2_extsel;
    cr2 |= (static_cast<std::uint32_t>(config.edge) & 0x3U) << k_cr2_exten;
    cr2 |= (1U << k_cr2_adon);
    reg(base + k_cr2) = cr2;

    (void)k_cr2_cont;
}

void adc_dma_start(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return;
    }

    std::uint32_t base = adc_base(id);
    std::uint32_t cr2 = reg(base + k_cr2);
    cr2 |= (1U << k_cr2_dma) | (1U << k_cr2_dds) | (1U << k_cr2_adon);
    reg(base + k_cr2) = cr2;
}

void adc_dma_stop(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return;
    }

    // Clear ADON/DMA/DDS only. Leave EXTSEL/EXTEN so adc_dma_start() can resume
    // without a full adc_dma_init() (RM0090 §13.8.1 lifecycle).
    std::uint32_t base = adc_base(id);
    std::uint32_t cr2 = reg(base + k_cr2);
    cr2 &= ~((1U << k_cr2_adon) | (1U << k_cr2_dma) | (1U << k_cr2_dds));
    reg(base + k_cr2) = cr2;
}

std::uint32_t adc_data_register(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return 0;
    }
    return adc_base(id) + k_dr;
}

// ── read ─────────────────────────────────────────────────────
std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    if (!is_valid_adc_id(id) || out_value == nullptr || channel > k_max_channel ||
        timeout_loops == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint32_t base = adc_base(id);
    set_sample_time(base, channel, s_sample_time[static_cast<std::uint8_t>(id)]);

    // One conversion in regular sequence.
    std::uint32_t sqr1 = reg(base + k_sqr1);
    sqr1 &= ~(0xFU << k_sqr1_l);
    reg(base + k_sqr1) = sqr1;
    reg(base + k_sqr3) = static_cast<std::uint32_t>(channel);

    // Clear EOC and start conversion.
    reg(base + k_sr) &= ~(1U << k_sr_eoc);
    reg(base + k_cr2) |= (1U << k_cr2_swstart);

    for (std::uint32_t i = 0; i < timeout_loops; ++i)
    {
        if (reg(base + k_sr) & (1U << k_sr_eoc))
        {
            *out_value = static_cast<std::uint16_t>(reg(base + k_dr) & 0xFFFFU);
            return ::hephaestus::hal::error::k_ok;
        }
    }

    return ::hephaestus::hal::error::k_timed_out;
}
} // namespace hal
} // namespace hephaestus
