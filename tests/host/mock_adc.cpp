// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock ADC implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/adc.cpp at link time.

#include "hephaestus/hal/adc.hpp"
#include "mock_registers.hpp"

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint8_t k_adc_count = 3;

bool is_valid_adc_id(adc_id id)
{
    return static_cast<std::uint8_t>(id) < k_adc_count;
}
} // namespace

void adc_init(const adc_config& config)
{
    if (!is_valid_adc_id(config.id))
    {
        return;
    }

    ::hephaestus::test::g_adc_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        static_cast<std::uint8_t>(config.resolution),
        static_cast<std::uint8_t>(config.align),
        static_cast<std::uint8_t>(config.sample_time),
    });
}

void adc_dma_init(const adc_dma_config& config)
{
    if (!is_valid_adc_id(config.id) || config.channel > 18U)
    {
        return;
    }

    ::hephaestus::test::g_adc_dma_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        config.channel,
        static_cast<std::uint8_t>(config.trigger),
        static_cast<std::uint8_t>(config.edge),
    });
}

void adc_dma_start(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return;
    }
    ++::hephaestus::test::g_adc_dma_start_count;
}

void adc_dma_stop(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return;
    }
    ++::hephaestus::test::g_adc_dma_stop_count;
}

std::uint32_t adc_data_register(adc_id id)
{
    if (!is_valid_adc_id(id))
    {
        return 0;
    }
    return 0x40012000U + (static_cast<std::uint32_t>(id) * 0x100U) + 0x4CU;
}

std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    if (!is_valid_adc_id(id) || out_value == nullptr || channel > 18U || timeout_loops == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::g_adc_read_calls.push_back({
        static_cast<std::uint8_t>(id),
        channel,
        timeout_loops,
    });

    *out_value = ::hephaestus::test::g_adc_read_value;
    return ::hephaestus::test::g_adc_read_status;
}
} // namespace hal
} // namespace hephaestus
