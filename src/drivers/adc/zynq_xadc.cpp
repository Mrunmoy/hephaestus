// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/adc_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_cfg = 0x00U;
constexpr std::uint32_t k_msts = 0x0CU;
constexpr std::uint32_t k_cmd_fifo = 0x10U;
constexpr std::uint32_t k_rd_fifo = 0x14U;
constexpr std::uint32_t k_mctl = 0x18U;

constexpr std::uint32_t k_cfg_startup = 0x80001114U;
constexpr std::uint32_t k_msts_cfifo_empty = 1U << 10U;
constexpr std::uint32_t k_msts_dfifo_empty = 1U << 8U;
constexpr std::uint32_t k_mctl_reset = 1U << 4U;

constexpr std::uint32_t k_drp_read_op = 0x1U << 26U;
constexpr std::uint32_t k_xadc_reset_cmd = 0x08030000U;
constexpr std::uint8_t k_max_logical_channel = 3U;

constexpr std::uint8_t channel_to_drp(std::uint8_t channel) noexcept
{
    switch (channel)
    {
        case 0U: return 0x00U;
        case 1U: return 0x01U;
        case 2U: return 0x02U;
        case 3U: return 0x06U;
        default: return 0xFFU;
    }
}
} // namespace

bool zynq_xadc::wait_cmd_fifo_empty(std::uint32_t timeout_loops) noexcept
{
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2U);
    }
    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        if ((m_env.bus->read32(m_desc.xadc_if_base, k_msts) & k_msts_cfifo_empty) != 0U)
        {
            return true;
        }
        if (m_env.bus->had_bus_fault())
        {
            return false;
        }
    }
    return false;
}

void zynq_xadc::drain_rd_fifo() noexcept
{
    for (std::uint32_t i = 0U; i < 16U; ++i)
    {
        if ((m_env.bus->read32(m_desc.xadc_if_base, k_msts) & k_msts_dfifo_empty) != 0U)
        {
            break;
        }
        [[maybe_unused]] const std::uint32_t discard =
            m_env.bus->read32(m_desc.xadc_if_base, k_rd_fifo);
    }
}

std::int32_t zynq_xadc::init(const hal::adc_config& config) noexcept
{
    if (m_env.bus == nullptr || m_env.clock == nullptr || config.id != hal::adc_id::adc1)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    if (m_hooks != nullptr && !m_hooks->ensure_pl_ready(*m_env.bus, *m_env.clock))
    {
        m_ready = false;
        return hal::error::k_io;
    }

    m_env.bus->write32(m_desc.xadc_if_base, k_mctl, k_mctl_reset);
    m_env.clock->delay_us(2U);
    m_env.bus->write32(m_desc.xadc_if_base, k_mctl, 0U);
    m_env.bus->write32(m_desc.xadc_if_base, k_cfg, k_cfg_startup);

    m_env.bus->write32(m_desc.xadc_if_base, k_cmd_fifo, k_xadc_reset_cmd);
    if (!wait_cmd_fifo_empty(m_desc.init_timeout_loops))
    {
        m_ready = false;
        return hal::error::k_timed_out;
    }

    for (std::uint32_t i = 0U; i < 16U; ++i)
    {
        m_env.bus->write32(m_desc.xadc_if_base, k_cmd_fifo, 0U);
    }
    if (!wait_cmd_fifo_empty(m_desc.init_timeout_loops))
    {
        m_ready = false;
        return hal::error::k_timed_out;
    }
    drain_rd_fifo();

    m_env.clock->delay_us(m_desc.settle_us);
    if (m_env.bus->had_bus_fault())
    {
        m_ready = false;
        return hal::error::k_io;
    }

    m_ready = true;
    return hal::error::k_ok;
}

void zynq_xadc::deinit() noexcept
{
    m_ready = false;
}

bool zynq_xadc::is_ready() const noexcept
{
    return m_ready;
}

std::int32_t zynq_xadc::read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                             std::uint32_t timeout_loops) noexcept
{
    if (!m_ready || m_env.bus == nullptr || id != hal::adc_id::adc1 || out_value == nullptr ||
        timeout_loops == 0U || channel > k_max_logical_channel)
    {
        return hal::error::k_invalid;
    }

    const std::uint8_t drp = channel_to_drp(channel);
    if (drp == 0xFFU)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    drain_rd_fifo();

    const std::uint32_t cmd = k_drp_read_op | (static_cast<std::uint32_t>(drp) << 16U);
    m_env.bus->write32(m_desc.xadc_if_base, k_cmd_fifo, cmd);
    if (!wait_cmd_fifo_empty(timeout_loops))
    {
        return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_timed_out;
    }
    [[maybe_unused]] const std::uint32_t discard =
        m_env.bus->read32(m_desc.xadc_if_base, k_rd_fifo);

    m_env.bus->write32(m_desc.xadc_if_base, k_cmd_fifo, 0U);
    if (!wait_cmd_fifo_empty(timeout_loops))
    {
        return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_timed_out;
    }

    const std::uint32_t raw = m_env.bus->read32(m_desc.xadc_if_base, k_rd_fifo);
    if (m_env.bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    *out_value = static_cast<std::uint16_t>((raw >> 4U) & 0x0FFFU);
    return hal::error::k_ok;
}

} // namespace hephaestus::drivers
