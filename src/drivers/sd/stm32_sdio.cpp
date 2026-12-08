// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/sd_driver.hpp"

#include <cstring>

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_power = 0x00U;
constexpr std::uint32_t k_clkcr = 0x04U;
constexpr std::uint32_t k_arg = 0x08U;
constexpr std::uint32_t k_cmd = 0x0CU;
constexpr std::uint32_t k_resp1 = 0x14U;
constexpr std::uint32_t k_resp2 = 0x18U;
constexpr std::uint32_t k_resp3 = 0x1CU;
constexpr std::uint32_t k_resp4 = 0x20U;
constexpr std::uint32_t k_dtimer = 0x24U;
constexpr std::uint32_t k_dlen = 0x28U;
constexpr std::uint32_t k_dctrl = 0x2CU;
constexpr std::uint32_t k_sta = 0x34U;
constexpr std::uint32_t k_icr = 0x38U;
constexpr std::uint32_t k_fifo = 0x80U;

constexpr std::uint32_t k_sta_ccrcfail = 1U << 0U;
constexpr std::uint32_t k_sta_dcrcfail = 1U << 1U;
constexpr std::uint32_t k_sta_ctimeout = 1U << 2U;
constexpr std::uint32_t k_sta_dtimeout = 1U << 3U;
constexpr std::uint32_t k_sta_txunderr = 1U << 4U;
constexpr std::uint32_t k_sta_rxoverr = 1U << 5U;
constexpr std::uint32_t k_sta_cmdrend = 1U << 6U;
constexpr std::uint32_t k_sta_cmdsent = 1U << 7U;
constexpr std::uint32_t k_sta_dataend = 1U << 8U;
constexpr std::uint32_t k_sta_dbckend = 1U << 10U;
constexpr std::uint32_t k_sta_txfifohe = 1U << 14U;
constexpr std::uint32_t k_sta_rxfifohf = 1U << 15U;
constexpr std::uint32_t k_sta_rxdavl = 1U << 21U;

constexpr std::uint32_t k_waitresp_none = 0U << 6U;
constexpr std::uint32_t k_waitresp_short = 1U << 6U;
constexpr std::uint32_t k_waitresp_long = 3U << 6U;
constexpr std::uint32_t k_cpsmen = 1U << 10U;
constexpr std::uint32_t k_dctrl_dten = 1U << 0U;
constexpr std::uint32_t k_dctrl_dtdir = 1U << 1U;
constexpr std::uint32_t k_dctrl_dmaen = 1U << 3U;
constexpr std::uint32_t k_icr_cmd_flags =
    k_sta_ccrcfail | k_sta_ctimeout | k_sta_cmdrend | k_sta_cmdsent;
constexpr std::uint32_t k_icr_clear_all = 0x00C007FFU;
constexpr std::uint32_t k_data_errors =
    k_sta_dcrcfail | k_sta_dtimeout | k_sta_txunderr | k_sta_rxoverr;
constexpr std::uint32_t k_data_timeout = 0xFFFFFFFFU;
constexpr std::uint32_t k_block_bytes = 512U;

hal::sdio_error map_data_error(std::uint32_t sta) noexcept
{
    if ((sta & k_sta_dcrcfail) != 0U)
    {
        return hal::sdio_error::crc_fail;
    }
    if ((sta & k_sta_dtimeout) != 0U)
    {
        return hal::sdio_error::timeout;
    }
    if ((sta & k_sta_txunderr) != 0U)
    {
        return hal::sdio_error::write_error;
    }
    if ((sta & k_sta_rxoverr) != 0U)
    {
        return hal::sdio_error::read_error;
    }
    return hal::sdio_error::ok;
}
} // namespace

void stm32_sdio::cleanup() noexcept
{
    m_env.bus->write32(m_desc.sdio_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_rxdavl) == 0U)
        {
            break;
        }
        [[maybe_unused]] const std::uint32_t discard = m_env.bus->read32(m_desc.sdio_base, k_fifo);
    }
    m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
}

bool stm32_sdio::start_dma(hal::dma_direction dir) noexcept
{
    if (m_dma == nullptr)
    {
        return false;
    }
    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma2;
    cfg.stream = hal::dma_stream::stream6;
    cfg.channel = hal::dma_channel::channel4;
    cfg.direction = dir;
    cfg.peripheral_size = hal::dma_data_size::word;
    cfg.memory_size = hal::dma_data_size::word;
    cfg.peripheral_increment = false;
    cfg.memory_increment = true;
    cfg.priority = hal::dma_priority::very_high;
    cfg.peripheral_flow = true;
    if (m_dma->init_stream(cfg) != hal::error::k_ok)
    {
        return false;
    }
    if (m_dma->start_transfer(
            hal::dma_controller::dma2, hal::dma_stream::stream6,
            static_cast<std::uint32_t>(m_desc.sdio_base + k_fifo),
            static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(m_dma_bounce.data())), 128U,
            nullptr, nullptr) != hal::error::k_ok)
    {
        return false;
    }
    return m_dma->disable_interrupt(hal::dma_controller::dma2, hal::dma_stream::stream6) ==
           hal::error::k_ok;
}

bool stm32_sdio::stop_dma() noexcept
{
    if (m_dma == nullptr)
    {
        return true;
    }
    return m_dma->stop_stream(hal::dma_controller::dma2, hal::dma_stream::stream6) ==
           hal::error::k_ok;
}

hal::sdio_error stm32_sdio::read_fifo_block(std::uint8_t* buf) noexcept
{
    for (std::uint32_t i = 0U; i < 128U; i += 8U)
    {
        std::uint32_t wait_count = 0U;
        while ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_rxfifohf) == 0U)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
            if ((sta & k_data_errors) != 0U)
            {
                cleanup();
                return map_data_error(sta);
            }
            if (m_env.bus->had_bus_fault())
            {
                cleanup();
                return hal::sdio_error::bus_error;
            }
            if (++wait_count > m_desc.cmd_timeout_polls)
            {
                cleanup();
                return hal::sdio_error::timeout;
            }
        }
        for (std::uint32_t j = 0U; j < 8U; ++j)
        {
            const std::uint32_t word = m_env.bus->read32(m_desc.sdio_base, k_fifo);
            const std::uint32_t offset = (i + j) * 4U;
            buf[offset + 0U] = static_cast<std::uint8_t>(word & 0xFFU);
            buf[offset + 1U] = static_cast<std::uint8_t>((word >> 8U) & 0xFFU);
            buf[offset + 2U] = static_cast<std::uint8_t>((word >> 16U) & 0xFFU);
            buf[offset + 3U] = static_cast<std::uint8_t>((word >> 24U) & 0xFFU);
        }
    }
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::write_fifo_block(const std::uint8_t* buf) noexcept
{
    for (std::uint32_t i = 0U; i < 128U; i += 8U)
    {
        std::uint32_t wait_count = 0U;
        while ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_txfifohe) == 0U)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
            if ((sta & k_data_errors) != 0U)
            {
                cleanup();
                return map_data_error(sta);
            }
            if (m_env.bus->had_bus_fault())
            {
                cleanup();
                return hal::sdio_error::bus_error;
            }
            if (++wait_count > m_desc.cmd_timeout_polls)
            {
                cleanup();
                return hal::sdio_error::timeout;
            }
        }
        for (std::uint32_t j = 0U; j < 8U; ++j)
        {
            const std::uint32_t offset = (i + j) * 4U;
            const std::uint32_t word = static_cast<std::uint32_t>(buf[offset + 0U]) |
                                       (static_cast<std::uint32_t>(buf[offset + 1U]) << 8U) |
                                       (static_cast<std::uint32_t>(buf[offset + 2U]) << 16U) |
                                       (static_cast<std::uint32_t>(buf[offset + 3U]) << 24U);
            m_env.bus->write32(m_desc.sdio_base, k_fifo, word);
        }
    }
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::bringup() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    m_env.bus->clear_bus_fault();
    if (m_hooks != nullptr)
    {
        m_hooks->prepare_pins_and_clocks(*m_env.bus);
    }
    m_env.bus->write32(m_desc.sdio_base, k_power, 0x03U);
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
    // Identification clock <= 400 kHz; ES0182: never enable BYPASS, NEGEDGE, or HWFC.
    m_env.bus->write32(m_desc.sdio_base, k_clkcr,
                       static_cast<std::uint32_t>(m_desc.ident_clkdiv) | (1U << 8U));
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
    return m_env.bus->had_bus_fault() ? hal::sdio_error::bus_error : hal::sdio_error::ok;
}

void stm32_sdio::set_transfer_mode(hal::sdio_transfer_mode mode) noexcept
{
    m_mode = mode;
}

hal::sdio_transfer_mode stm32_sdio::transfer_mode() const noexcept
{
    return m_mode;
}

std::uint32_t stm32_sdio::dma_fallback_count() const noexcept
{
    return m_dma_fallback;
}

void stm32_sdio::note_dma_fallback() noexcept
{
    ++m_dma_fallback;
}

hal::sdio_error stm32_sdio::send_command(std::uint8_t index, std::uint32_t arg,
                                         hal::sd_response_type resp) noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    m_last_resp.fill(0U);
    m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
    m_env.bus->write32(m_desc.sdio_base, k_arg, arg);

    std::uint32_t wait_resp = k_waitresp_none;
    if (resp == hal::sd_response_type::long_r)
    {
        wait_resp = k_waitresp_long;
    }
    else if (resp != hal::sd_response_type::none)
    {
        wait_resp = k_waitresp_short;
    }

    m_env.bus->write32(m_desc.sdio_base, k_cmd,
                       (static_cast<std::uint32_t>(index) & 0x3FU) | wait_resp | k_cpsmen);

    if (resp == hal::sd_response_type::none)
    {
        for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
        {
            if ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_cmdsent) != 0U)
            {
                m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
                return hal::sdio_error::ok;
            }
        }
        return hal::sdio_error::timeout;
    }

    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
        if ((sta & k_sta_ctimeout) != 0U)
        {
            m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
            return hal::sdio_error::timeout;
        }
        if ((sta & k_sta_ccrcfail) != 0U)
        {
            if (resp == hal::sd_response_type::r3)
            {
                m_last_resp[0U] = m_env.bus->read32(m_desc.sdio_base, k_resp1);
                m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
                return hal::sdio_error::ok;
            }
            m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
            return hal::sdio_error::crc_fail;
        }
        if ((sta & k_sta_cmdrend) != 0U)
        {
            m_last_resp[0U] = m_env.bus->read32(m_desc.sdio_base, k_resp1);
            m_last_resp[1U] = m_env.bus->read32(m_desc.sdio_base, k_resp2);
            m_last_resp[2U] = m_env.bus->read32(m_desc.sdio_base, k_resp3);
            m_last_resp[3U] = m_env.bus->read32(m_desc.sdio_base, k_resp4);
            m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_cmd_flags);
            return hal::sdio_error::ok;
        }
    }
    return hal::sdio_error::timeout;
}

std::uint32_t stm32_sdio::response(std::uint8_t word_index) const noexcept
{
    return (word_index < 4U) ? m_last_resp[word_index] : 0U;
}

hal::sdio_error stm32_sdio::set_data_clock() noexcept
{
    m_env.bus->write32(m_desc.sdio_base, k_clkcr,
                       static_cast<std::uint32_t>(m_desc.data_clkdiv) | (1U << 8U));
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::begin_read_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    m_byte_count = byte_count;
    m_use_dma = (m_mode == hal::sdio_transfer_mode::dma) && (byte_count == k_block_bytes) &&
                (m_dma != nullptr);
    cleanup();
    if (m_use_dma && !start_dma(hal::dma_direction::periph_to_memory))
    {
        m_use_dma = false;
    }
    if (m_use_dma)
    {
        m_env.bus->write32(m_desc.sdio_base, k_dtimer, k_data_timeout);
        m_env.bus->write32(m_desc.sdio_base, k_dlen, byte_count);
        m_env.bus->write32(m_desc.sdio_base, k_dctrl,
                           k_dctrl_dten | k_dctrl_dtdir | k_dctrl_dmaen | (9U << 4U));
        return hal::sdio_error::ok;
    }
    m_env.bus->write32(m_desc.sdio_base, k_dtimer, k_data_timeout);
    m_env.bus->write32(m_desc.sdio_base, k_dlen, byte_count);
    m_env.bus->write32(m_desc.sdio_base, k_dctrl, k_dctrl_dten | k_dctrl_dtdir | (9U << 4U));
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::complete_read_transfer(std::uint8_t* buf,
                                                   std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_bytes))
    {
        return hal::sdio_error::bus_error;
    }

    if (m_use_dma)
    {
        hal::sdio_error err = hal::sdio_error::ok;
        std::uint32_t wait_count = 0U;
        while ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_dataend) == 0U)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
            if ((sta & k_data_errors) != 0U)
            {
                [[maybe_unused]] const bool stopped = stop_dma();
                cleanup();
                err = map_data_error(sta);
                break;
            }
            if (++wait_count > m_desc.cmd_timeout_polls)
            {
                [[maybe_unused]] const bool stopped = stop_dma();
                cleanup();
                err = hal::sdio_error::timeout;
                break;
            }
        }
        const bool dma_idle =
            stop_dma() && !m_dma->is_busy(hal::dma_controller::dma2, hal::dma_stream::stream6);
        if (err == hal::sdio_error::ok && dma_idle)
        {
            std::memcpy(buf, m_dma_bounce.data(), k_block_bytes);
            return hal::sdio_error::ok;
        }
        if (err == hal::sdio_error::ok)
        {
            err = hal::sdio_error::bus_error;
        }
        ++m_dma_fallback;
        m_use_dma = false;
        m_dma_failed_need_retry = true;
        return err;
    }

    for (std::uint32_t b = 0U; b < block_count; ++b)
    {
        const hal::sdio_error err =
            read_fifo_block(buf + (static_cast<std::size_t>(b) * k_block_bytes));
        if (err != hal::sdio_error::ok)
        {
            return err;
        }
    }

    std::uint32_t wait_count = 0U;
    while ((m_env.bus->read32(m_desc.sdio_base, k_sta) & k_sta_dataend) == 0U)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
        if ((sta & k_data_errors) != 0U)
        {
            cleanup();
            return map_data_error(sta);
        }
        if (++wait_count > m_desc.cmd_timeout_polls)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
    }
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::begin_write_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    m_byte_count = byte_count;
    m_use_dma = (m_mode == hal::sdio_transfer_mode::dma) && (byte_count == k_block_bytes) &&
                (m_dma != nullptr);
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdio::complete_write_transfer(const std::uint8_t* buf,
                                                    std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_bytes))
    {
        return hal::sdio_error::bus_error;
    }

    if (m_use_dma)
    {
        std::memcpy(m_dma_bounce.data(), buf, k_block_bytes);
        if (!start_dma(hal::dma_direction::memory_to_periph))
        {
            m_use_dma = false;
            m_dma_failed_need_retry = true;
            return hal::sdio_error::bus_error;
        }
        m_env.bus->write32(m_desc.sdio_base, k_dtimer, k_data_timeout);
        m_env.bus->write32(m_desc.sdio_base, k_dlen, m_byte_count);
        m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
        m_env.bus->write32(m_desc.sdio_base, k_dctrl, k_dctrl_dten | k_dctrl_dmaen | (9U << 4U));

        hal::sdio_error err = hal::sdio_error::ok;
        std::uint32_t wait_count = 0U;
        while (true)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
            if ((sta & k_data_errors) != 0U)
            {
                [[maybe_unused]] const bool stopped = stop_dma();
                cleanup();
                err = map_data_error(sta);
                break;
            }
            if ((sta & k_sta_dataend) != 0U && (sta & k_sta_dbckend) != 0U)
            {
                break;
            }
            if (++wait_count > m_desc.cmd_timeout_polls)
            {
                [[maybe_unused]] const bool stopped = stop_dma();
                cleanup();
                err = hal::sdio_error::timeout;
                break;
            }
        }
        const bool dma_idle =
            stop_dma() && !m_dma->is_busy(hal::dma_controller::dma2, hal::dma_stream::stream6);
        if (err == hal::sdio_error::ok && dma_idle)
        {
            return hal::sdio_error::ok;
        }
        if (err == hal::sdio_error::ok)
        {
            err = hal::sdio_error::bus_error;
        }
        ++m_dma_fallback;
        m_use_dma = false;
        m_dma_failed_need_retry = true;
        return err;
    }

    m_env.bus->write32(m_desc.sdio_base, k_dtimer, k_data_timeout);
    m_env.bus->write32(m_desc.sdio_base, k_dlen, m_byte_count);
    m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
    m_env.bus->write32(m_desc.sdio_base, k_dctrl, k_dctrl_dten | (9U << 4U));

    for (std::uint32_t b = 0U; b < block_count; ++b)
    {
        const hal::sdio_error err =
            write_fifo_block(buf + (static_cast<std::size_t>(b) * k_block_bytes));
        if (err != hal::sdio_error::ok)
        {
            return err;
        }
    }

    std::uint32_t wait_count = 0U;
    while (true)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdio_base, k_sta);
        if ((sta & k_data_errors) != 0U)
        {
            cleanup();
            return map_data_error(sta);
        }
        if ((sta & k_sta_dataend) != 0U && (sta & k_sta_dbckend) != 0U)
        {
            break;
        }
        if (++wait_count > m_desc.cmd_timeout_polls)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
    }
    return hal::sdio_error::ok;
}

void stm32_sdio::finish_transfer() noexcept
{
    m_env.bus->write32(m_desc.sdio_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdio_base, k_icr, k_icr_clear_all);
    m_use_dma = false;
    m_dma_failed_need_retry = false;
}

void stm32_sdio::abort_transfer() noexcept
{
    [[maybe_unused]] const bool stopped = stop_dma();
    cleanup();
    m_use_dma = false;
    m_dma_failed_need_retry = false;
}

bool stm32_sdio::dma_failed_need_retry() const noexcept
{
    return m_dma_failed_need_retry;
}

void stm32_sdio::clear_dma_retry() noexcept
{
    m_dma_failed_need_retry = false;
}

} // namespace hephaestus::drivers
