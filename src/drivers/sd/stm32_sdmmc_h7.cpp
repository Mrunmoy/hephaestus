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
constexpr std::uint32_t k_idmactrl = 0x50U;
constexpr std::uint32_t k_idmabase0 = 0x58U;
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
// RM0433 SDMMC_STA bit 12. Data path state machine active.
constexpr std::uint32_t k_sta_dpsmact = 1U << 12U;
constexpr std::uint32_t k_sta_txfifohe = 1U << 14U;
constexpr std::uint32_t k_sta_rxfifohf = 1U << 15U;
constexpr std::uint32_t k_sta_idmate = 1U << 27U;

constexpr std::uint32_t k_waitresp_none = 0U;
constexpr std::uint32_t k_waitresp_short = 1U << 8U;
constexpr std::uint32_t k_waitresp_short_no_crc = 2U << 8U;
constexpr std::uint32_t k_waitresp_long = 3U << 8U;
constexpr std::uint32_t k_cpsmen = 1U << 12U;
constexpr std::uint32_t k_cmd_trans = 1U << 6U;
constexpr std::uint32_t k_dctrl_dtdir = 1U << 1U;
constexpr std::uint32_t k_dctrl_block512 = 9U << 4U;
constexpr std::uint32_t k_dctrl_fiforst = 1U << 13U;
constexpr std::uint32_t k_idmaen = 1U;
constexpr std::uint32_t k_clkcr_hwfc_en = 1U << 17U;
constexpr std::uint32_t k_icr_cmd_flags =
    k_sta_ccrcfail | k_sta_ctimeout | k_sta_cmdrend | k_sta_cmdsent;
constexpr std::uint32_t k_icr_clear_all = 0x1FE00FFFU;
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

hal::sdio_error stm32_sdmmc_h7::stop_idma() noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, k_dctrl_fiforst);
    for (std::uint32_t i = 0U; i < 32U; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_dpsmact) == 0U)
        {
            m_idma_held = false;
            m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
            return hal::sdio_error::ok;
        }
    }
    m_idma_held = true;
    return hal::sdio_error::device_owned;
}

void stm32_sdmmc_h7::cleanup() noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    const hal::sdio_error idma = stop_idma();
    if (idma != hal::sdio_error::ok)
    {
        m_idma_held = true;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, k_dctrl_fiforst);
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_rxfifohf) == 0U)
        {
            break;
        }
        const std::uint32_t drained = m_env.bus->read32(m_desc.sdmmc_base, k_fifo);
        if (m_env.bus->had_bus_fault() ||
            (drained == 0U && (m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_rxfifohf) == 0U))
        {
            break;
        }
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
}

void stm32_sdmmc_h7::config_data(std::uint32_t byte_length, bool card_to_host) noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_dtimer, k_data_timeout);
    m_env.bus->write32(m_desc.sdmmc_base, k_dlen, byte_length);
    std::uint32_t dctrl = k_dctrl_block512;
    if (card_to_host)
    {
        dctrl |= k_dctrl_dtdir;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, dctrl);
}

hal::sdio_error stm32_sdmmc_h7::wait_data_end() noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.data_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if (m_env.bus->had_bus_fault())
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_sta_idmate) != 0U)
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_data_errors) != 0U)
        {
            return map_data_error(sta);
        }
        if ((sta & k_sta_dataend) != 0U)
        {
            return hal::sdio_error::ok;
        }
    }
    return hal::sdio_error::timeout;
}

hal::sdio_error stm32_sdmmc_h7::read_fifo_block(std::uint8_t* buf) noexcept
{
    for (std::uint32_t i = 0U; i < 128U; i += 8U)
    {
        std::uint32_t wait_count = 0U;
        while ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_rxfifohf) == 0U)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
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
        for (std::uint32_t j = 0U; j < 8U; ++j)
        {
            const std::uint32_t word = m_env.bus->read32(m_desc.sdmmc_base, k_fifo);
            const std::uint32_t offset = (i + j) * 4U;
            buf[offset + 0U] = static_cast<std::uint8_t>(word);
            buf[offset + 1U] = static_cast<std::uint8_t>(word >> 8U);
            buf[offset + 2U] = static_cast<std::uint8_t>(word >> 16U);
            buf[offset + 3U] = static_cast<std::uint8_t>(word >> 24U);
        }
    }
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::write_fifo_block(const std::uint8_t* buf) noexcept
{
    std::uint32_t remaining = k_block_bytes;
    const std::uint8_t* src = buf;
    std::uint32_t wait_count = 0U;
    while ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & (k_data_errors | k_sta_dataend)) == 0U)
    {
        if ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_txfifohe) != 0U &&
            remaining >= 32U)
        {
            for (std::uint32_t j = 0U; j < 8U; ++j)
            {
                const std::uint32_t word = static_cast<std::uint32_t>(src[0U]) |
                                           (static_cast<std::uint32_t>(src[1U]) << 8U) |
                                           (static_cast<std::uint32_t>(src[2U]) << 16U) |
                                           (static_cast<std::uint32_t>(src[3U]) << 24U);
                m_env.bus->write32(m_desc.sdmmc_base, k_fifo, word);
                src += 4U;
            }
            remaining -= 32U;
            wait_count = 0U;
        }
        if (++wait_count > m_desc.data_timeout_polls)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
    }
    const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
    if ((sta & k_data_errors) != 0U)
    {
        cleanup();
        return map_data_error(sta);
    }
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::bringup() noexcept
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
    m_env.bus->write32(m_desc.sdmmc_base, k_power, 0x03U);
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_clkcr,
                       static_cast<std::uint32_t>(m_desc.ident_clkdiv) | k_clkcr_hwfc_en);
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
    return m_env.bus->had_bus_fault() ? hal::sdio_error::bus_error : hal::sdio_error::ok;
}

void stm32_sdmmc_h7::set_transfer_mode(hal::sdio_transfer_mode mode) noexcept
{
    m_mode = mode;
}

hal::sdio_transfer_mode stm32_sdmmc_h7::transfer_mode() const noexcept
{
    return m_mode;
}

std::uint32_t stm32_sdmmc_h7::dma_fallback_count() const noexcept
{
    return m_dma_fallback;
}

void stm32_sdmmc_h7::note_dma_fallback() noexcept
{
    ++m_dma_fallback;
}

hal::sdio_error stm32_sdmmc_h7::send_command(std::uint8_t index, std::uint32_t arg,
                                             hal::sd_response_type resp) noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    m_last_resp.fill(0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    m_env.bus->write32(m_desc.sdmmc_base, k_arg, arg);

    std::uint32_t wait_resp = k_waitresp_none;
    if (resp == hal::sd_response_type::long_r)
    {
        wait_resp = k_waitresp_long;
    }
    else if (resp == hal::sd_response_type::r3)
    {
        wait_resp = k_waitresp_short_no_crc;
    }
    else if (resp != hal::sd_response_type::none)
    {
        wait_resp = k_waitresp_short;
    }

    std::uint32_t extra = 0U;
    if (m_cmd_trans_armed && (index == 17U || index == 18U || index == 24U || index == 25U))
    {
        extra = k_cmd_trans;
        m_cmd_trans_armed = false;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd,
                       (static_cast<std::uint32_t>(index) & 0x3FU) | wait_resp | k_cpsmen | extra);

    if (resp == hal::sd_response_type::none)
    {
        for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
        {
            if ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_cmdsent) != 0U)
            {
                m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
                return hal::sdio_error::ok;
            }
        }
        return hal::sdio_error::timeout;
    }

    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if ((sta & k_sta_ctimeout) != 0U)
        {
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
            return hal::sdio_error::timeout;
        }
        if ((sta & k_sta_ccrcfail) != 0U)
        {
            if (resp == hal::sd_response_type::r3 || index == 41U)
            {
                m_last_resp[0U] = m_env.bus->read32(m_desc.sdmmc_base, k_resp1);
                m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
                return hal::sdio_error::ok;
            }
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
            return hal::sdio_error::crc_fail;
        }
        if ((sta & k_sta_cmdrend) != 0U)
        {
            m_last_resp[0U] = m_env.bus->read32(m_desc.sdmmc_base, k_resp1);
            m_last_resp[1U] = m_env.bus->read32(m_desc.sdmmc_base, k_resp2);
            m_last_resp[2U] = m_env.bus->read32(m_desc.sdmmc_base, k_resp3);
            m_last_resp[3U] = m_env.bus->read32(m_desc.sdmmc_base, k_resp4);
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
            return hal::sdio_error::ok;
        }
    }
    return hal::sdio_error::timeout;
}

std::uint32_t stm32_sdmmc_h7::response(std::uint8_t word_index) const noexcept
{
    return (word_index < 4U) ? m_last_resp[word_index] : 0U;
}

hal::sdio_error stm32_sdmmc_h7::set_data_clock() noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_clkcr,
                       static_cast<std::uint32_t>(m_desc.data_clkdiv) | k_clkcr_hwfc_en);
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::begin_read_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    m_byte_count = byte_count;
    m_use_dma = (m_mode == hal::sdio_transfer_mode::dma) && (byte_count == k_block_bytes);
    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    config_data(byte_count, true);
    if (m_use_dma)
    {
        const auto bounce_addr = reinterpret_cast<std::uintptr_t>(m_idma_bounce.data());
        if (m_env.cache != nullptr)
        {
            m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
            m_env.cache->invalidate_from_device(bounce_addr, k_block_bytes);
            m_env.cache->data_sync_barrier();
        }
        m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
        m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    }
    m_cmd_trans_armed = true;
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::complete_read_transfer(std::uint8_t* buf,
                                                       std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_bytes))
    {
        return hal::sdio_error::bus_error;
    }

    if (m_use_dma)
    {
        const hal::sdio_error err = wait_data_end();
        m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
        if (stop_idma() != hal::sdio_error::ok)
        {
            return hal::sdio_error::device_owned;
        }
        if (err == hal::sdio_error::ok)
        {
            if (m_env.cache != nullptr)
            {
                m_env.cache->invalidate_from_device(
                    reinterpret_cast<std::uintptr_t>(m_idma_bounce.data()), k_block_bytes);
                m_env.cache->data_sync_barrier();
            }
            std::memcpy(buf, m_idma_bounce.data(), k_block_bytes);
            m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
            return hal::sdio_error::ok;
        }
        ++m_dma_fallback;
        m_use_dma = false;
        m_dma_failed_need_retry = true;
        cleanup();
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
    const hal::sdio_error err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    if (err != hal::sdio_error::ok)
    {
        cleanup();
        return err;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::begin_write_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    m_byte_count = byte_count;
    m_use_dma = false;
    cleanup();
    config_data(byte_count, false);
    m_cmd_trans_armed = true;
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::complete_write_transfer(const std::uint8_t* buf,
                                                        std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_bytes))
    {
        return hal::sdio_error::bus_error;
    }

    for (std::uint32_t b = 0U; b < block_count; ++b)
    {
        const hal::sdio_error err =
            write_fifo_block(buf + (static_cast<std::size_t>(b) * k_block_bytes));
        if (err != hal::sdio_error::ok)
        {
            return err;
        }
    }
    const hal::sdio_error err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    if (err != hal::sdio_error::ok)
    {
        cleanup();
        return err;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return hal::sdio_error::ok;
}

void stm32_sdmmc_h7::finish_transfer() noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    m_use_dma = false;
    m_dma_failed_need_retry = false;
    m_cmd_trans_armed = false;
}

void stm32_sdmmc_h7::abort_transfer() noexcept
{
    cleanup();
    m_use_dma = false;
    m_dma_failed_need_retry = m_idma_held;
    m_cmd_trans_armed = false;
}

bool stm32_sdmmc_h7::dma_failed_need_retry() const noexcept
{
    return m_dma_failed_need_retry;
}

void stm32_sdmmc_h7::clear_dma_retry() noexcept
{
    m_dma_failed_need_retry = false;
}

hal::sdio_error stm32_sdmmc_h7::idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept
{
    if (buf == nullptr || m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    config_data(k_block_bytes, true);
    const auto bounce_addr = reinterpret_cast<std::uintptr_t>(m_idma_bounce.data());
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
        m_env.cache->invalidate_from_device(bounce_addr, k_block_bytes);
        m_env.cache->data_sync_barrier();
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    m_env.bus->write32(m_desc.sdmmc_base, k_arg, addr);
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 17U | k_waitresp_short | k_cpsmen | k_cmd_trans);

    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if ((sta & k_sta_ctimeout) != 0U)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
        if ((sta & k_sta_ccrcfail) != 0U)
        {
            cleanup();
            return hal::sdio_error::crc_fail;
        }
        if ((sta & k_sta_cmdrend) != 0U)
        {
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
            break;
        }
        if ((i + 1U) == m_desc.cmd_timeout_polls)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
    }

    const hal::sdio_error err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    if (err != hal::sdio_error::ok)
    {
        cleanup();
        return err;
    }
    if (m_env.cache != nullptr)
    {
        m_env.cache->invalidate_from_device(bounce_addr, k_block_bytes);
        m_env.cache->data_sync_barrier();
    }
    std::memcpy(buf, m_idma_bounce.data(), k_block_bytes);
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::idma_write_block(std::uint32_t addr,
                                                 const std::uint8_t* buf) noexcept
{
    if (buf == nullptr || m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    std::memcpy(m_idma_bounce.data(), buf, k_block_bytes);
    const auto bounce_addr = reinterpret_cast<std::uintptr_t>(m_idma_bounce.data());
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
        m_env.cache->data_sync_barrier();
    }

    cleanup();
    config_data(k_block_bytes, false);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    m_env.bus->write32(m_desc.sdmmc_base, k_arg, addr);
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 24U | k_waitresp_short | k_cpsmen | k_cmd_trans);

    bool cmd_ok = false;
    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if ((sta & (k_sta_ctimeout | k_sta_ccrcfail)) != 0U)
        {
            break;
        }
        if ((sta & k_sta_cmdrend) != 0U)
        {
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
            cmd_ok = true;
            break;
        }
    }
    if (!cmd_ok)
    {
        cleanup();
        return hal::sdio_error::timeout;
    }

    const hal::sdio_error data_err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    if (data_err != hal::sdio_error::ok)
    {
        cleanup();
    }
    return data_err;
}

} // namespace hephaestus::drivers
