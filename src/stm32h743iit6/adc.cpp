// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 ADC stub
//
// XADC integration is not part of the current PYNQ-Z2 port.

#include "hephaestus/hal/adc.hpp"

namespace hephaestus
{
namespace hal
{
// ── init ─────────────────────────────────────────────────────
void adc_init(const adc_config& /* config */) {}

void adc_dma_init(const adc_dma_config& /* config */) {}

void adc_dma_start(adc_id /* id */) {}

void adc_dma_stop(adc_id /* id */) {}

std::uint32_t adc_data_register(adc_id /* id */)
{
    return 0;
}

// ── read ─────────────────────────────────────────────────────
std::int32_t adc_read(adc_id /* id */, std::uint8_t /* channel */, std::uint16_t* /* out_value */,
                      std::uint32_t /* timeout_loops */)
{
    return ::hephaestus::hal::error::k_no_sys;
}
} // namespace hal
} // namespace hephaestus
