// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"

#include "hephaestus/drivers/adc_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_adc_v2 s_adc{hephaestus::drivers::k_stm32f207_adc_desc,
                                        hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_adc_v2>);
} // namespace

namespace hephaestus::hal
{

void adc_init(const adc_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_adc.init(config);
}

void adc_dma_init(const adc_dma_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_adc.dma_init(config);
}

void adc_dma_start(adc_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_adc.dma_start(id);
}

void adc_dma_stop(adc_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_adc.dma_stop(id);
}

std::uint32_t adc_data_register(adc_id id)
{
    return s_adc.data_register(id);
}

std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    return s_adc.read(id, channel, out_value, timeout_loops);
}

} // namespace hephaestus::hal
