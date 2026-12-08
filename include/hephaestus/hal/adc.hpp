// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file adc.hpp
/// @brief Analog-to-digital conversion.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief ADC instance.
// ── types ────────────────────────────────────────────────────
enum class adc_id : std::uint8_t
{
    adc1 = 0,
    adc2,
    adc3
};

/// @brief Conversion resolution.
enum class adc_resolution : std::uint8_t
{
    bits12 = 0,
    bits10 = 1,
    bits8 = 2,
    bits6 = 3
};

/// @brief Result alignment in the data register.
enum class adc_align : std::uint8_t
{
    right = 0,
    left = 1
};

/// @brief Sample time.
enum class adc_sample_time : std::uint8_t
{
    cycles3 = 0,
    cycles15 = 1,
    cycles28 = 2,
    cycles56 = 3,
    cycles84 = 4,
    cycles112 = 5,
    cycles144 = 6,
    cycles480 = 7
};

/// @brief ADC instance configuration.
struct adc_config
{
    adc_id id;
    adc_resolution resolution = adc_resolution::bits12;
    adc_align align = adc_align::right;
    adc_sample_time sample_time = adc_sample_time::cycles84;
    /// @brief Set ADC3_CCR.VREFEN before ADEN. RM0433 §25.7.2 and Table 209
    /// (ADC3 VINP[19]). Ignored as an error on ADC1 and ADC2.
    bool enable_vrefint = false;
};

/// @brief Regular-group external trigger source (ADC_CR2.EXTSEL). RM0090 Table 68.
enum class adc_ext_trigger : std::uint8_t
{
    tim2_trgo = 0x6,
    tim3_trgo = 0x8,
    tim4_cc4 = 0x9,
    tim5_cc1 = 0xA,
};

/// @brief External trigger edge (ADC_CR2.EXTEN). RM0090 §13.12.
enum class adc_trigger_edge : std::uint8_t
{
    none = 0,
    rising = 1,
    falling = 2,
    both = 3,
};

/// @brief Timer-triggered DMA acquisition configuration (single regular channel).
/// F407 uses trigger/edge only. H743 also requires samples and maps the shared
/// trigger names onto RM0433 Table 212 (see stm32_adc_h7::dma_init).
struct adc_dma_config
{
    adc_id id;
    std::uint8_t channel = 0;
    adc_ext_trigger trigger = adc_ext_trigger::tim3_trgo;
    adc_trigger_edge edge = adc_trigger_edge::rising;
    adc_resolution resolution = adc_resolution::bits12;
    adc_align align = adc_align::right;
    adc_sample_time sample_time = adc_sample_time::cycles84;
    std::uint16_t* samples = nullptr;
    std::uint16_t sample_count = 0;
    void (*dma_notify)(void* arg, std::uint8_t flags) = nullptr;
    void* dma_notify_arg = nullptr;
};

/// @brief Initialize ADC controller for single conversion mode.
/// @param config Peripheral configuration.
// ── init ─────────────────────────────────────────────────────
void adc_init(const adc_config& config);

/// @brief Configure ADC for hardware-triggered DMA (CR2 DMA+DDS, EXTSEL/EXTEN).
/// Leaves ADON set; conversions begin when the trigger fires after adc_dma_start().
/// @param config Peripheral configuration.
void adc_dma_init(const adc_dma_config& config);

/// @brief Arm DMA requests and external trigger (does not SWSTART).
/// @param id Peripheral instance.
void adc_dma_start(adc_id id);

/// @brief Disarm DMA requests and external trigger; clear ADON.
/// @param id Peripheral instance.
void adc_dma_stop(adc_id id);

/// @brief Peripheral address of ADC_DR for DMA PAR.
/// @param id Peripheral instance.
/// @return DR register address, or 0 if invalid.
[[nodiscard]] std::uint32_t adc_data_register(adc_id id);

/// @brief Single-shot polled conversion. Returns global status code (k_ok / k_invalid /
/// k_timed_out).
/// @param id Peripheral instance.
/// @param channel Channel index.
/// @param out_value Sample written on success.
/// @param timeout_loops Poll iterations before timeout.
// ── read ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                    std::uint32_t timeout_loops);

/// @brief One software-triggered DMA read of the channel last programmed on this ADC.
/// H743 implements it. Other SoCs do not provide this symbol.
[[nodiscard]] std::int32_t adc_transfer_dma(adc_id id, std::uint16_t* buffer, std::uint16_t count,
                                            bool circular, std::uint32_t timeout_loops);

/// @brief Map an accepted conversion to a status code.
/// @param accepted True when the transfer was queued.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] constexpr std::int32_t adc_request_to_status(bool accepted)
{
    return accepted ? ::hephaestus::hal::error::k_ok : ::hephaestus::hal::error::k_invalid;
}

} // namespace hal
} // namespace hephaestus
