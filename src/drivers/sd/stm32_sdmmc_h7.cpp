// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/sd_driver.hpp"

#include <cstring>
#include <limits>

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
constexpr std::uint32_t k_idmabsize = 0x54U;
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
constexpr std::uint32_t k_sta_dabort = 1U << 11U;
// RM0433 SDMMC_STA bit 12. Data path state machine active.
constexpr std::uint32_t k_sta_dpsmact = 1U << 12U;
constexpr std::uint32_t k_sta_cpsmact = 1U << 13U;
constexpr std::uint32_t k_sta_txfifohe = 1U << 14U;
constexpr std::uint32_t k_sta_rxfifohf = 1U << 15U;
constexpr std::uint32_t k_sta_busyd0 = 1U << 20U;
constexpr std::uint32_t k_sta_busyd0end = 1U << 21U;
constexpr std::uint32_t k_sta_idmate = 1U << 27U;

constexpr std::uint32_t k_waitresp_none = 0U;
constexpr std::uint32_t k_waitresp_short = 1U << 8U;
constexpr std::uint32_t k_waitresp_short_no_crc = 2U << 8U;
constexpr std::uint32_t k_waitresp_long = 3U << 8U;
constexpr std::uint32_t k_cpsmen = 1U << 12U;
constexpr std::uint32_t k_cmd_trans = 1U << 6U;
constexpr std::uint32_t k_cmd_stop = 1U << 7U;
constexpr std::uint32_t k_dctrl_dtdir = 1U << 1U;
constexpr std::uint32_t k_dctrl_block512 = 9U << 4U;
constexpr std::uint32_t k_dctrl_fiforst = 1U << 13U;
constexpr std::uint32_t k_idmaen = 1U;
constexpr std::uint32_t k_clkcr_widbus_4bit = 1U << 14U;
constexpr std::uint32_t k_clkcr_hwfc_en = 1U << 17U;
constexpr std::uint32_t k_icr_cmd_flags =
    k_sta_ccrcfail | k_sta_ctimeout | k_sta_cmdrend | k_sta_cmdsent;
constexpr std::uint32_t k_icr_clear_all = 0x1FE00FFFU;
constexpr std::uint32_t k_data_errors =
    k_sta_dcrcfail | k_sta_dtimeout | k_sta_txunderr | k_sta_rxoverr;
constexpr std::uint32_t k_data_timeout = 0xFFFFFFFFU;
constexpr std::uint32_t k_block_bytes = 512U;
constexpr std::uint32_t k_max_dlen_bytes = 0x01FFFFFFU; // SDMMC_DLENR DATALENGTH[24:0]
constexpr std::uint32_t k_max_idma_blocks = k_max_dlen_bytes / k_block_bytes;
constexpr std::uint32_t k_r1_error_mask = 0xFDF98008U;
constexpr std::uint32_t k_r1_ready_for_data = 1U << 8U;

[[nodiscard]] hal::sdio_error map_data_error(std::uint32_t sta) noexcept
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

template <std::size_t PtrBytes>
struct h7_idma_addr_check
{
    [[nodiscard]] static bool check(std::uintptr_t addr, std::uintptr_t end_incl,
                                    bool write_to_memory) noexcept
    {
        // On 64-bit hosts, reject explicit 32-bit STM32H743 non-IDMA physical address ranges
        // while permitting host stack/heap virtual addresses (> 4 GiB or non-colliding).
        if (end_incl <= 0xFFFFFFFFULL)
        {
            const auto overlaps = [&](std::uintptr_t lo, std::uintptr_t hi_incl) noexcept -> bool
            { return addr <= hi_incl && end_incl >= lo; };
            if (overlaps(0x00000000U, 0x0000FFFFU) || // ITCM
                overlaps(0x20000000U, 0x2001FFFFU) || // DTCM
                overlaps(0x30000000U, 0x30047FFFU) || // D2 SRAM1/2/3
                overlaps(0x38000000U, 0x3800FFFFU) || // D3 SRAM4
                overlaps(0x38800000U, 0x38800FFFU) || // Backup RAM
                overlaps(0x40000000U, 0x5FFFFFFFU) || // Peripherals
                overlaps(0xE0000000U, 0xFFFFFFFFU))   // Cortex-M system space
            {
                return false;
            }
            if (write_to_memory && overlaps(0x08000000U, 0x081FFFFFU))
            {
                return false;
            }
        }
        return true;
    }
};

template <>
struct h7_idma_addr_check<4U>
{
    [[nodiscard]] static bool check(std::uintptr_t addr, std::uintptr_t end_incl,
                                    bool write_to_memory) noexcept
    {
        const auto in_range = [&](std::uintptr_t lo, std::uintptr_t hi_incl) noexcept -> bool
        { return addr >= lo && end_incl <= hi_incl; };

        if (in_range(0x24000000U, 0x2407FFFFU) || // D1 AXI SRAM
            in_range(0x60000000U, 0x8FFFFFFFU) || // FMC external memory
            in_range(0xC0000000U, 0xDFFFFFFFU))   // FMC SDRAM
        {
            return true;
        }
        if (!write_to_memory &&
            (in_range(0x08000000U, 0x081FFFFFU) || // Flash Bank 1 & 2 (read source only)
             in_range(0x90000000U, 0x9FFFFFFFU)))  // QuadSPI memory-mapped (read source only)
        {
            return true;
        }
        return false;
    }
};

/// @brief Check RM0433 §2.1.6 Table 3 / §2.3 bus-master accessibility for STM32H743 SDMMC1 IDMA.
/// SDMMC1 masters the D1 AXI switch matrix (AXI SRAM, FMC, QSPI, Flash read-only).
/// ITCM, DTCM, D2 SRAM1/2/3, D3 SRAM4, Backup RAM, and MMIO are unreachable and trigger IDMATE.
[[nodiscard]] bool is_h7_idma_accessible_address(std::uintptr_t addr, std::size_t bytes,
                                                 bool write_to_memory) noexcept
{
    if (bytes == 0U || bytes > (std::numeric_limits<std::uintptr_t>::max() - addr))
    {
        return false;
    }
    const std::uintptr_t end_incl = addr + (bytes - 1U);
    return h7_idma_addr_check<sizeof(std::uintptr_t)>::check(addr, end_incl, write_to_memory);
}

[[nodiscard]] hal::sdio_error validate_idma_buffer(const core::environment& env,
                                                   std::uintptr_t addr, std::size_t bytes,
                                                   bool write_to_memory) noexcept
{
    // RM0433 §55.10.17: SDMMC_IDMABASE0R[1:0] are hardwired zero (must be 4-byte aligned).
    if ((addr & 3U) != 0U)
    {
        return hal::sdio_error::unsupported;
    }
    if (!is_h7_idma_accessible_address(addr, bytes, write_to_memory))
    {
        return hal::sdio_error::unsupported;
    }
    if (env.cache != nullptr && env.allows_privileged_cache_ops())
    {
        if (!range_owns_cache_lines(addr, bytes, env.cache->maintenance_line_bytes()))
        {
            return hal::sdio_error::unsupported;
        }
    }
    return hal::sdio_error::ok;
}

} // namespace

hal::sdio_error stm32_sdmmc_h7::stop_idma() noexcept
{
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    // RM0433 §55.10.9: FIFORST is only effective when IDMAEN == 0 and DPSMACT == 1.
    if ((m_env.bus->read32(m_desc.sdmmc_base, k_idmactrl) & k_idmaen) == 0U)
    {
        m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, k_dctrl_fiforst);
    }
    for (std::uint32_t i = 0U; i < 16384U; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if ((sta & k_sta_dpsmact) == 0U)
        {
            // RM0433 §55.10.15: IDMAEN can only be cleared when DPSMACT == 0.
            m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
            m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
            m_idma_held = false;
            return hal::sdio_error::ok;
        }
    }
    m_idma_held = true;
    return hal::sdio_error::device_owned;
}

void stm32_sdmmc_h7::recover_idma_error(bool has_r1, bool force_cmd12) noexcept
{
    const auto saved_resp = m_last_resp;
    const bool dpsm_active = (m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_dpsmact) != 0U;
    bool sent_cmd12 = false;
    if (has_r1)
    {
        const std::uint32_t card_state = (saved_resp[0U] >> 9U) & 0xFU;
        const bool card_in_transfer = (card_state == 5U || card_state == 6U || card_state == 7U);
        if (card_in_transfer)
        {
            static_cast<void>(wait_cmd_short(12U, 0U, false, true));
            sent_cmd12 = true;
        }
        else if (dpsm_active)
        {
            // Card stayed in tran (e.g. OUT_OF_RANGE on CMD18/CMD25); use legal CMD13+CMDSTOP
            // when RCA is known so CPSM aborts host DPSM without latching ILLEGAL_COMMAND.
            if (m_rca != 0U)
            {
                static_cast<void>(wait_cmd_short(13U, m_rca << 16U, false, true));
            }
            else
            {
                static_cast<void>(wait_cmd_short(12U, 0U, false, true));
                sent_cmd12 = true;
            }
        }
    }
    else if (force_cmd12 || dpsm_active)
    {
        static_cast<void>(wait_cmd_short(12U, 0U, false, true));
        sent_cmd12 = true;
    }

    cleanup();
    if (sent_cmd12 && m_rca != 0U && !m_idma_held)
    {
        static_cast<void>(wait_cmd_short(13U, m_rca << 16U, false, false));
    }
    m_last_resp = saved_resp;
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
        // Check IDMATE before DATAEND (ES0392 erratum 2.8.3).
        if ((sta & k_sta_idmate) != 0U)
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_data_errors) != 0U)
        {
            return map_data_error(sta);
        }
        if ((sta & k_sta_dabort) != 0U)
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_sta_dataend) != 0U)
        {
            return hal::sdio_error::ok;
        }
    }
    return hal::sdio_error::timeout;
}

hal::sdio_error stm32_sdmmc_h7::wait_cmd_short(std::uint8_t index, std::uint32_t arg,
                                               bool cmd_trans, bool cmd_stop) noexcept
{
    m_last_resp.fill(0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
    m_env.bus->write32(m_desc.sdmmc_base, k_arg, arg);
    const std::uint32_t flags = (static_cast<std::uint32_t>(index) & 0x3FU) | k_waitresp_short |
                                k_cpsmen | (cmd_trans ? k_cmd_trans : 0U) |
                                (cmd_stop ? k_cmd_stop : 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, flags);

    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if (m_env.bus->had_bus_fault())
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_sta_ctimeout) != 0U)
        {
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
            return hal::sdio_error::timeout;
        }
        if ((sta & k_sta_ccrcfail) != 0U)
        {
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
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

hal::sdio_error stm32_sdmmc_h7::wait_card_tran_ready() noexcept
{
    bool busy_cleared = false;
    for (std::uint32_t i = 0U; i < m_desc.data_timeout_polls; ++i)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if (m_env.bus->had_bus_fault())
        {
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_sta_busyd0) == 0U)
        {
            busy_cleared = true;
            m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_sta_busyd0end);
            break;
        }
    }
    if (!busy_cleared)
    {
        return hal::sdio_error::timeout;
    }

    if (m_rca == 0U)
    {
        return hal::sdio_error::ok;
    }

    for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
    {
        const hal::sdio_error cmd_err = wait_cmd_short(13U, m_rca << 16U, false, false);
        if (cmd_err != hal::sdio_error::ok)
        {
            return cmd_err;
        }
        const std::uint32_t r1 = m_last_resp[0U];
        if ((r1 & k_r1_error_mask) != 0U)
        {
            return hal::sdio_error::bus_error;
        }
        const std::uint32_t state = (r1 >> 9U) & 0xFU;
        if (state == 4U && (r1 & k_r1_ready_for_data) != 0U)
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
        while (true)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
            if (m_env.bus->had_bus_fault())
            {
                cleanup();
                return hal::sdio_error::bus_error;
            }
            if ((sta & k_sta_rxfifohf) != 0U)
            {
                break;
            }
            if ((sta & k_data_errors) != 0U)
            {
                cleanup();
                return map_data_error(sta);
            }
            if (++wait_count > m_desc.data_timeout_polls)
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
    // Push all 512 bytes for this block; DATAEND only asserts once all DLEN blocks complete.
    while (remaining >= 32U)
    {
        const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
        if (m_env.bus->had_bus_fault())
        {
            cleanup();
            return hal::sdio_error::bus_error;
        }
        if ((sta & k_data_errors) != 0U)
        {
            cleanup();
            return map_data_error(sta);
        }
        if ((sta & k_sta_txfifohe) != 0U)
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
            continue;
        }
        if (++wait_count > m_desc.data_timeout_polls)
        {
            cleanup();
            return hal::sdio_error::timeout;
        }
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
    m_bus_4bit = false;
    m_rca = 0U;
    m_use_dma = false;
    m_dma_failed_need_retry = false;
    m_cmd_trans_armed = false;
    m_idma_held = (m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_dpsmact) != 0U;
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

void stm32_sdmmc_h7::set_rca(std::uint32_t rca) noexcept
{
    m_rca = rca & 0xFFFFU;
}

std::uint32_t stm32_sdmmc_h7::rca() const noexcept
{
    return m_rca;
}

std::uint32_t stm32_sdmmc_h7::idma_transfer_count() const noexcept
{
    return m_idma_transfers;
}

hal::sdio_error stm32_sdmmc_h7::set_bus_width_4bit(bool enable_4bit) noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
    if ((sta & (k_sta_dpsmact | k_sta_cpsmact)) != 0U)
    {
        return hal::sdio_error::device_owned;
    }
    m_bus_4bit = enable_4bit;
    return set_data_clock();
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
    else if (index == 12U && (m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_dpsmact) != 0U)
    {
        extra = k_cmd_stop;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd,
                       (static_cast<std::uint32_t>(index) & 0x3FU) | wait_resp | k_cpsmen | extra);

    if (resp == hal::sd_response_type::none)
    {
        for (std::uint32_t i = 0U; i < m_desc.cmd_timeout_polls; ++i)
        {
            if (m_env.bus->had_bus_fault())
            {
                return hal::sdio_error::bus_error;
            }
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
        if (m_env.bus->had_bus_fault())
        {
            return hal::sdio_error::bus_error;
        }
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
            if (index == 3U)
            {
                m_rca = (m_last_resp[0U] >> 16U) & 0xFFFFU;
            }
            else if ((index == 7U || index == 13U || index == 55U) && ((arg >> 16U) != 0U))
            {
                m_rca = (arg >> 16U) & 0xFFFFU;
            }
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
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    std::uint32_t clkcr = static_cast<std::uint32_t>(m_desc.data_clkdiv) | k_clkcr_hwfc_en;
    if (m_bus_4bit)
    {
        clkcr |= k_clkcr_widbus_4bit;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_clkcr, clkcr);
    return m_env.bus->had_bus_fault() ? hal::sdio_error::bus_error : hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::begin_read_transfer(std::uint32_t byte_count) noexcept
{
    if (m_env.bus == nullptr || byte_count == 0U || (byte_count % k_block_bytes) != 0U ||
        byte_count > k_max_dlen_bytes)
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
        if (!is_h7_idma_accessible_address(bounce_addr, k_block_bytes, true))
        {
            m_use_dma = false;
            return hal::sdio_error::unsupported;
        }
        if (m_env.cache != nullptr)
        {
            m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
            m_env.cache->invalidate_from_device(bounce_addr, k_block_bytes);
            m_env.cache->data_sync_barrier();
        }
        m_env.bus->write32(m_desc.sdmmc_base, k_idmabsize, 0U);
        m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
        m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
        ++m_idma_transfers;
    }
    m_cmd_trans_armed = true;
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::complete_read_transfer(std::uint8_t* buf,
                                                       std::uint32_t block_count) noexcept
{
    if (m_env.bus == nullptr || buf == nullptr || block_count == 0U ||
        block_count > k_max_idma_blocks || m_byte_count != (block_count * k_block_bytes))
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
    if (m_env.bus == nullptr || byte_count == 0U || (byte_count % k_block_bytes) != 0U ||
        byte_count > k_max_dlen_bytes)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    m_byte_count = byte_count;
    m_use_dma = false;
    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    config_data(byte_count, false);
    m_cmd_trans_armed = true;
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::complete_write_transfer(const std::uint8_t* buf,
                                                        std::uint32_t block_count) noexcept
{
    if (m_env.bus == nullptr || buf == nullptr || block_count == 0U ||
        block_count > k_max_idma_blocks || m_byte_count != (block_count * k_block_bytes))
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
    m_byte_count = 0U;
    m_dma_failed_need_retry = false;
    m_cmd_trans_armed = false;
}

void stm32_sdmmc_h7::abort_transfer() noexcept
{
    if ((m_env.bus->read32(m_desc.sdmmc_base, k_sta) & k_sta_dpsmact) != 0U && !m_idma_held)
    {
        // Best-effort CMD12 + CMDSTOP when SDMMC_CK is active so DPSM exits Wait_R/Send cleanly.
        m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_cmd_flags);
        m_env.bus->write32(m_desc.sdmmc_base, k_arg, 0U);
        m_env.bus->write32(m_desc.sdmmc_base, k_cmd,
                           12U | k_waitresp_short | k_cpsmen | k_cmd_stop);
        for (std::uint32_t i = 0U; i < 1024U; ++i)
        {
            const std::uint32_t sta = m_env.bus->read32(m_desc.sdmmc_base, k_sta);
            if ((sta & k_sta_dpsmact) == 0U ||
                (sta & (k_sta_cmdrend | k_sta_ctimeout | k_sta_ccrcfail)) != 0U)
            {
                break;
            }
        }
    }
    cleanup();
    m_use_dma = false;
    m_byte_count = 0U;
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
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    const auto bounce_addr = reinterpret_cast<std::uintptr_t>(m_idma_bounce.data());
    if (!is_h7_idma_accessible_address(bounce_addr, k_block_bytes, true))
    {
        return hal::sdio_error::unsupported;
    }
    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    config_data(k_block_bytes, true);
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
        m_env.cache->invalidate_from_device(bounce_addr, k_block_bytes);
        m_env.cache->data_sync_barrier();
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabsize, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    ++m_idma_transfers;

    const hal::sdio_error cmd_err = wait_cmd_short(17U, addr, true, false);
    if (cmd_err != hal::sdio_error::ok)
    {
        cleanup();
        return cmd_err;
    }

    const hal::sdio_error err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, 0U);
    if (err != hal::sdio_error::ok)
    {
        cleanup();
        return err;
    }
    if (stop_idma() != hal::sdio_error::ok)
    {
        return hal::sdio_error::device_owned;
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
    const auto bounce_addr = reinterpret_cast<std::uintptr_t>(m_idma_bounce.data());
    if (!is_h7_idma_accessible_address(bounce_addr, k_block_bytes, false))
    {
        return hal::sdio_error::unsupported;
    }
    std::memcpy(m_idma_bounce.data(), buf, k_block_bytes);
    if (m_env.cache != nullptr)
    {
        m_env.cache->clean_for_device(bounce_addr, k_block_bytes);
        m_env.cache->data_sync_barrier();
    }

    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }
    config_data(k_block_bytes, false);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabsize, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(bounce_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    ++m_idma_transfers;

    const hal::sdio_error cmd_err = wait_cmd_short(24U, addr, true, false);
    if (cmd_err != hal::sdio_error::ok)
    {
        cleanup();
        return cmd_err;
    }

    const hal::sdio_error data_err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);
    if (data_err != hal::sdio_error::ok)
    {
        cleanup();
        return data_err;
    }
    if (stop_idma() != hal::sdio_error::ok)
    {
        return hal::sdio_error::device_owned;
    }
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return hal::sdio_error::ok;
}

hal::sdio_error stm32_sdmmc_h7::idma_read_blocks(std::uint32_t addr, std::uint8_t* buf,
                                                 std::uint32_t block_count) noexcept
{
    if (buf == nullptr || m_env.bus == nullptr || block_count == 0U ||
        block_count > k_max_idma_blocks)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }

    const auto buf_addr = reinterpret_cast<std::uintptr_t>(buf);
    const std::size_t byte_count = static_cast<std::size_t>(block_count) * k_block_bytes;
    const hal::sdio_error valid_err = validate_idma_buffer(m_env, buf_addr, byte_count, true);
    if (valid_err != hal::sdio_error::ok)
    {
        return valid_err;
    }

    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }

    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(buf_addr, byte_count);
        m_env.cache->invalidate_from_device(buf_addr, byte_count);
        m_env.cache->data_sync_barrier();
    }

    config_data(static_cast<std::uint32_t>(byte_count), true);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabsize, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(buf_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    ++m_idma_transfers;

    const std::uint8_t cmd_idx = (block_count > 1U) ? 18U : 17U;
    const hal::sdio_error cmd_err = wait_cmd_short(cmd_idx, addr, true, false);
    if (cmd_err != hal::sdio_error::ok)
    {
        recover_idma_error(false, false);
        return m_idma_held ? hal::sdio_error::device_owned : cmd_err;
    }
    if ((m_last_resp[0U] & k_r1_error_mask) != 0U)
    {
        recover_idma_error(true, false);
        return m_idma_held ? hal::sdio_error::device_owned : hal::sdio_error::bus_error;
    }

    const hal::sdio_error data_err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);

    if (data_err != hal::sdio_error::ok)
    {
        recover_idma_error(false, block_count > 1U);
        return m_idma_held ? hal::sdio_error::device_owned : data_err;
    }

    if (stop_idma() != hal::sdio_error::ok)
    {
        return hal::sdio_error::device_owned;
    }

    hal::sdio_error stop_err = hal::sdio_error::ok;
    if (block_count > 1U)
    {
        stop_err = wait_cmd_short(12U, 0U, false, true);
    }

    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->invalidate_from_device(buf_addr, byte_count);
        m_env.cache->data_sync_barrier();
    }

    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return stop_err;
}

hal::sdio_error stm32_sdmmc_h7::idma_write_blocks(std::uint32_t addr, const std::uint8_t* buf,
                                                  std::uint32_t block_count) noexcept
{
    if (buf == nullptr || m_env.bus == nullptr || block_count == 0U ||
        block_count > k_max_idma_blocks)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }

    const auto buf_addr = reinterpret_cast<std::uintptr_t>(buf);
    const std::size_t byte_count = static_cast<std::size_t>(block_count) * k_block_bytes;
    const hal::sdio_error valid_err = validate_idma_buffer(m_env, buf_addr, byte_count, false);
    if (valid_err != hal::sdio_error::ok)
    {
        return valid_err;
    }

    cleanup();
    if (m_idma_held)
    {
        return hal::sdio_error::device_owned;
    }

    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(buf_addr, byte_count);
        m_env.cache->data_sync_barrier();
    }

    config_data(static_cast<std::uint32_t>(byte_count), false);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabsize, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_idmabase0, static_cast<std::uint32_t>(buf_addr));
    m_env.bus->write32(m_desc.sdmmc_base, k_idmactrl, k_idmaen);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    ++m_idma_transfers;

    const std::uint8_t cmd_idx = (block_count > 1U) ? 25U : 24U;
    const hal::sdio_error cmd_err = wait_cmd_short(cmd_idx, addr, true, false);
    if (cmd_err != hal::sdio_error::ok)
    {
        recover_idma_error(false, false);
        return m_idma_held ? hal::sdio_error::device_owned : cmd_err;
    }
    if ((m_last_resp[0U] & k_r1_error_mask) != 0U)
    {
        recover_idma_error(true, false);
        return m_idma_held ? hal::sdio_error::device_owned : hal::sdio_error::bus_error;
    }

    const hal::sdio_error data_err = wait_data_end();
    m_env.bus->write32(m_desc.sdmmc_base, k_cmd, 0U);

    if (data_err != hal::sdio_error::ok)
    {
        recover_idma_error(false, block_count > 1U);
        return m_idma_held ? hal::sdio_error::device_owned : data_err;
    }

    if (stop_idma() != hal::sdio_error::ok)
    {
        return hal::sdio_error::device_owned;
    }

    if (block_count > 1U)
    {
        const hal::sdio_error stop_err = wait_cmd_short(12U, 0U, false, false);
        if (stop_err != hal::sdio_error::ok)
        {
            cleanup();
            return stop_err;
        }
    }

    const hal::sdio_error tran_err = wait_card_tran_ready();
    m_env.bus->write32(m_desc.sdmmc_base, k_dctrl, 0U);
    m_env.bus->write32(m_desc.sdmmc_base, k_icr, k_icr_clear_all);
    return tran_err;
}

} // namespace hephaestus::drivers
