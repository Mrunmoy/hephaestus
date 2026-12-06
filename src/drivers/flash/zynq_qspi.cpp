// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/flash_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_cr = 0x00U;
constexpr std::uint32_t k_isr = 0x04U;
constexpr std::uint32_t k_idr = 0x0CU;
constexpr std::uint32_t k_en = 0x14U;
constexpr std::uint32_t k_txd0 = 0x1CU;
constexpr std::uint32_t k_rxd = 0x20U;
constexpr std::uint32_t k_tx_thres = 0x28U;
constexpr std::uint32_t k_rx_thres = 0x2CU;
constexpr std::uint32_t k_txd1 = 0x80U;
constexpr std::uint32_t k_txd2 = 0x84U;
constexpr std::uint32_t k_txd3 = 0x88U;
constexpr std::uint32_t k_lqspi_cfg = 0xA0U;

constexpr std::uint32_t k_cr_if_mode = 1U << 31U;
constexpr std::uint32_t k_cr_hold_b = 1U << 19U;
constexpr std::uint32_t k_cr_manual_cs = 1U << 14U;
constexpr std::uint32_t k_cr_ss_mask = 0xFU << 10U;
constexpr std::uint32_t k_cr_fifo_width = 0x3U << 6U;
constexpr std::uint32_t k_cr_baud_shift = 3U;
constexpr std::uint32_t k_cr_mstr_en = 1U << 0U;

constexpr std::uint32_t k_isr_tx_ow = 1U << 2U;
constexpr std::uint32_t k_isr_rx_ne = 1U << 4U;
constexpr std::uint32_t k_isr_all = 0x7FU;

constexpr std::uint8_t k_cmd_rd_id = 0x9FU;
constexpr std::uint8_t k_cmd_read = 0x03U;
constexpr std::uint8_t k_cmd_wren = 0x06U;
constexpr std::uint8_t k_cmd_rdsr = 0x05U;
constexpr std::uint8_t k_cmd_se = 0xD8U;
constexpr std::uint8_t k_cmd_pp = 0x02U;
constexpr std::uint8_t k_sr_wip = 0x01U;
} // namespace

void zynq_qspi::cs_assert() noexcept
{
    std::uint32_t cr = m_env.bus->read32(m_desc.base, k_cr);
    cr = (cr & ~k_cr_ss_mask) | (0xEU << 10U);
    m_env.bus->write32(m_desc.base, k_cr, cr);
}

void zynq_qspi::cs_release() noexcept
{
    m_env.bus->set_bits32(m_desc.base, k_cr, k_cr_ss_mask);
}

void zynq_qspi::drain_rx() noexcept
{
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((m_env.bus->read32(m_desc.base, k_isr) & k_isr_rx_ne) == 0U)
        {
            break;
        }
        [[maybe_unused]] const std::uint32_t discard = m_env.bus->read32(m_desc.base, k_rxd);
    }
}

bool zynq_qspi::wait_tx_empty(std::uint32_t polls) noexcept
{
    for (std::uint32_t i = 0U; i < polls; ++i)
    {
        if ((m_env.bus->read32(m_desc.base, k_isr) & k_isr_tx_ow) != 0U)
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

bool zynq_qspi::xfer_word(std::uint32_t tx_off, std::uint32_t data, std::uint32_t* rx_out) noexcept
{
    drain_rx();
    if (!wait_tx_empty(m_desc.tx_poll_limit))
    {
        return false;
    }
    m_env.bus->write32(m_desc.base, tx_off, data);

    for (std::uint32_t i = 0U; i < m_desc.tx_poll_limit; ++i)
    {
        const std::uint32_t isr = m_env.bus->read32(m_desc.base, k_isr);
        if ((isr & (k_isr_tx_ow | k_isr_rx_ne)) != 0U)
        {
            break;
        }
        if (m_env.bus->had_bus_fault())
        {
            return false;
        }
    }

    for (std::uint32_t i = 0U; i < m_desc.tx_poll_limit; ++i)
    {
        if ((m_env.bus->read32(m_desc.base, k_isr) & k_isr_rx_ne) != 0U)
        {
            const std::uint32_t got = m_env.bus->read32(m_desc.base, k_rxd);
            if (rx_out != nullptr)
            {
                *rx_out = got;
            }
            return true;
        }
    }
    return false;
}

bool zynq_qspi::xfer_bytes(const std::uint8_t* tx, std::uint8_t* rx, std::uint32_t len) noexcept
{
    std::uint32_t off = 0U;
    while (off < len)
    {
        const std::uint32_t rem = len - off;
        if (rem >= 4U)
        {
            std::uint32_t word = 0xFFFFFFFFU;
            if (tx != nullptr)
            {
                word = static_cast<std::uint32_t>(tx[off]) |
                       (static_cast<std::uint32_t>(tx[off + 1U]) << 8U) |
                       (static_cast<std::uint32_t>(tx[off + 2U]) << 16U) |
                       (static_cast<std::uint32_t>(tx[off + 3U]) << 24U);
            }
            std::uint32_t got = 0U;
            if (!xfer_word(k_txd0, word, &got))
            {
                return false;
            }
            if (rx != nullptr)
            {
                rx[off] = static_cast<std::uint8_t>(got);
                rx[off + 1U] = static_cast<std::uint8_t>(got >> 8U);
                rx[off + 2U] = static_cast<std::uint8_t>(got >> 16U);
                rx[off + 3U] = static_cast<std::uint8_t>(got >> 24U);
            }
            off += 4U;
        }
        else
        {
            std::uint32_t word = 0U;
            for (std::uint32_t i = 0U; i < rem; ++i)
            {
                const std::uint8_t byte = (tx != nullptr) ? tx[off + i] : 0xFFU;
                word |= static_cast<std::uint32_t>(byte) << (8U * i);
            }
            const std::uint32_t tx_reg = (rem == 1U) ? k_txd1 : (rem == 2U) ? k_txd2 : k_txd3;
            std::uint32_t got = 0U;
            if (!xfer_word(tx_reg, word, &got))
            {
                return false;
            }
            if (rx != nullptr)
            {
                for (std::uint32_t i = 0U; i < rem; ++i)
                {
                    const std::uint32_t shift = 8U * (4U - rem + i);
                    rx[off + i] = static_cast<std::uint8_t>(got >> shift);
                }
            }
            off += rem;
        }
    }
    return true;
}

bool zynq_qspi::wait_not_busy(std::uint32_t polls) noexcept
{
    for (std::uint32_t i = 0U; i < polls; ++i)
    {
        const std::uint8_t tx[4] = {k_cmd_rdsr, 0xFFU, 0xFFU, 0xFFU};
        std::uint8_t rx[4] = {};
        cs_assert();
        const bool ok = xfer_bytes(tx, rx, 4U);
        cs_release();
        if (!ok)
        {
            return false;
        }
        if ((rx[1] & k_sr_wip) == 0U)
        {
            return true;
        }
    }
    return false;
}

std::int32_t zynq_qspi::init() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_env.bus->clear_bus_fault();
    if (m_hooks != nullptr)
    {
        m_hooks->prepare_board_clocks_and_pins(*m_env.bus);
    }

    m_env.bus->write32(m_desc.base, k_en, 0U);
    m_env.bus->write32(m_desc.base, k_idr, k_isr_all);
    m_env.bus->write32(m_desc.base, k_lqspi_cfg, 0U);
    m_env.bus->write32(m_desc.base, k_tx_thres, 1U);
    m_env.bus->write32(m_desc.base, k_rx_thres, 1U);
    drain_rx();

    const std::uint32_t cr = k_cr_if_mode | k_cr_hold_b | k_cr_manual_cs | k_cr_ss_mask |
                             k_cr_fifo_width | k_cr_mstr_en | (3U << k_cr_baud_shift);
    m_env.bus->write32(m_desc.base, k_cr, cr);
    m_env.bus->write32(m_desc.base, k_en, 1U);
    [[maybe_unused]] const bool tx_ready = wait_tx_empty(10000U);

    if (m_env.bus->had_bus_fault())
    {
        m_ready = false;
        return hal::error::k_io;
    }

    m_ready = true;
    return hal::error::k_ok;
}

void zynq_qspi::deinit() noexcept
{
    if (m_env.bus != nullptr)
    {
        cs_release();
        m_env.bus->write32(m_desc.base, k_en, 0U);
    }
    m_ready = false;
}

bool zynq_qspi::is_ready() const noexcept
{
    return m_ready;
}

std::int32_t zynq_qspi::read_id(std::uint8_t id[3]) noexcept
{
    if (!m_ready || id == nullptr || m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env.bus->clear_bus_fault();
    const std::uint8_t tx[4] = {k_cmd_rd_id, 0xFFU, 0xFFU, 0xFFU};
    std::uint8_t rx[4] = {};
    cs_assert();
    const bool ok = xfer_bytes(tx, rx, 4U);
    cs_release();
    if (!ok)
    {
        return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_timed_out;
    }
    id[0] = rx[1];
    id[1] = rx[2];
    id[2] = rx[3];
    if (id[0] == 0x00U || id[0] == 0xFFU)
    {
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::int32_t zynq_qspi::read(std::uint32_t addr, void* buf, std::uint32_t len) noexcept
{
    if (!m_ready || buf == nullptr || len == 0U || len > (0xFFFFFFFFU - addr) ||
        m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env.bus->clear_bus_fault();
    auto* out = static_cast<std::uint8_t*>(buf);
    const std::uint8_t hdr_tx[4] = {k_cmd_read, static_cast<std::uint8_t>(addr >> 16U),
                                    static_cast<std::uint8_t>(addr >> 8U),
                                    static_cast<std::uint8_t>(addr)};
    std::uint8_t hdr_rx[4] = {};
    cs_assert();
    if (!xfer_bytes(hdr_tx, hdr_rx, 4U) || !xfer_bytes(nullptr, out, len))
    {
        cs_release();
        return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_timed_out;
    }
    cs_release();
    return hal::error::k_ok;
}

std::int32_t zynq_qspi::erase_sector(std::uint32_t addr) noexcept
{
    if (!m_ready || (addr % m_desc.sector_size) != 0U || addr < m_desc.protected_end ||
        m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env.bus->clear_bus_fault();
    const std::uint8_t wren = k_cmd_wren;
    cs_assert();
    if (!xfer_bytes(&wren, nullptr, 1U))
    {
        cs_release();
        return hal::error::k_timed_out;
    }
    cs_release();

    const std::uint8_t se[4] = {k_cmd_se, static_cast<std::uint8_t>(addr >> 16U),
                                static_cast<std::uint8_t>(addr >> 8U),
                                static_cast<std::uint8_t>(addr)};
    cs_assert();
    if (!xfer_bytes(se, nullptr, 4U))
    {
        cs_release();
        return hal::error::k_timed_out;
    }
    cs_release();
    return wait_not_busy(m_desc.wip_poll_limit) ? hal::error::k_ok : hal::error::k_timed_out;
}

std::int32_t zynq_qspi::program_page(std::uint32_t addr, const void* data,
                                     std::uint32_t len) noexcept
{
    if (!m_ready || data == nullptr || len == 0U || len > m_desc.page_size ||
        addr < m_desc.protected_end || ((addr % m_desc.page_size) + len) > m_desc.page_size ||
        m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env.bus->clear_bus_fault();
    const auto* in = static_cast<const std::uint8_t*>(data);

    const std::uint8_t wren = k_cmd_wren;
    cs_assert();
    if (!xfer_bytes(&wren, nullptr, 1U))
    {
        cs_release();
        return hal::error::k_timed_out;
    }
    cs_release();

    const std::uint8_t hdr[4] = {k_cmd_pp, static_cast<std::uint8_t>(addr >> 16U),
                                 static_cast<std::uint8_t>(addr >> 8U),
                                 static_cast<std::uint8_t>(addr)};
    cs_assert();
    if (!xfer_bytes(hdr, nullptr, 4U) || !xfer_bytes(in, nullptr, len))
    {
        cs_release();
        return hal::error::k_timed_out;
    }
    cs_release();
    return wait_not_busy(m_desc.wip_poll_limit) ? hal::error::k_ok : hal::error::k_timed_out;
}

} // namespace hephaestus::drivers
