// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/adc.hpp"

#include "hephaestus/drivers/adc_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_adc_h7 s_adc{hephaestus::drivers::k_stm32h743_adc_desc,
                                        hephaestus::soc::env(), &hephaestus::soc::dma_driver()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_adc_h7>);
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
    const auto idx = static_cast<std::size_t>(id);
    if (idx >= hephaestus::drivers::k_stm32h743_adc_desc.bases.size())
    {
        return 0U;
    }
    return static_cast<std::uint32_t>(hephaestus::drivers::k_stm32h743_adc_desc.bases[idx] + 0x40U);
}

std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    return s_adc.read(id, channel, out_value, timeout_loops);
}

std::int32_t adc_transfer_dma(adc_id id, std::uint16_t* buffer, std::uint16_t count, bool circular,
                              std::uint32_t timeout_loops)
{
    return s_adc.transfer_dma(id, buffer, count, circular, timeout_loops);
}

} // namespace hephaestus::hal
