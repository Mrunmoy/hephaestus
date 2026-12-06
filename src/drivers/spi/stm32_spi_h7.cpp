// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/spi_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §50.12 register map.
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_cr2 = 0x04U;
constexpr std::uint32_t k_cfg1 = 0x08U;
constexpr std::uint32_t k_cfg2 = 0x0CU;
constexpr std::uint32_t k_sr = 0x14U;
constexpr std::uint32_t k_ifcr = 0x18U;
constexpr std::uint32_t k_txdr = 0x20U;
constexpr std::uint32_t k_rxdr = 0x30U;

constexpr std::uint32_t k_cr1_spe = 1U << 0U;
constexpr std::uint32_t k_cr1_cstart = 1U << 9U;
constexpr std::uint32_t k_cr1_ssi = 1U << 12U;

constexpr std::uint32_t k_cfg1_dsize_shift = 0U;
constexpr std::uint32_t k_cfg1_mbr_shift = 28U;
constexpr std::uint32_t k_dsize_8 = 7U;
constexpr std::uint32_t k_dsize_16 = 15U;

constexpr std::uint32_t k_cfg2_master = 1U << 22U;
constexpr std::uint32_t k_cfg2_lsbfirst = 1U << 23U;
constexpr std::uint32_t k_cfg2_cpha = 1U << 24U;
constexpr std::uint32_t k_cfg2_cpol = 1U << 25U;
constexpr std::uint32_t k_cfg2_ssm = 1U << 26U;

constexpr std::uint32_t k_sr_rxp = 1U << 0U;
constexpr std::uint32_t k_sr_txp = 1U << 1U;
constexpr std::uint32_t k_sr_eot = 1U << 3U;
constexpr std::uint32_t k_sr_udr = 1U << 5U;
constexpr std::uint32_t k_sr_ovr = 1U << 6U;
constexpr std::uint32_t k_sr_modf = 1U << 9U;
constexpr std::uint32_t k_sr_faults = k_sr_udr | k_sr_ovr | k_sr_modf;

constexpr std::uint32_t k_ifcr_eotc = 1U << 3U;
constexpr std::uint32_t k_ifcr_udrc = 1U << 5U;
constexpr std::uint32_t k_ifcr_ovrc = 1U << 6U;
constexpr std::uint32_t k_ifcr_modfc = 1U << 9U;
constexpr std::uint32_t k_ifcr_suspc = 1U << 11U;

} // namespace

// RM0433 §2.3 boundary addresses. SPI4..SPI6 stay outside the 3-instance HAL id space.
const stm32_spi_h7_descriptor k_stm32h743_spi_desc{{{{0x40013000U}, {0x40003800U}, {0x40003C00U}}}};

stm32_spi_h7::stm32_spi_h7(const stm32_spi_h7_descriptor& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_spi_h7::valid_id(hal::spi_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < 3U;
}

std::size_t stm32_spi_h7::index_of(hal::spi_id id) noexcept
{
    return static_cast<std::size_t>(id);
}

std::int32_t stm32_spi_h7::init(const hal::spi_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }
    if (!config.software_nss)
    {
        // Hardware NSS / multi-master is not brought up on this controller yet.
        return hal::error::k_no_sys;
    }

    const std::size_t idx = index_of(config.id);
    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(idx, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(idx, m_owner_id, m_env->domain);
            if (acq != hal::error::k_ok)
            {
                return acq;
            }
            acquired_now = true;
        }
    }

    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clock_token_spi(config.id));
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now)
        {
            [[maybe_unused]] const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        }
        return clk_rc;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);

    std::uint32_t cfg1 = (static_cast<std::uint32_t>(config.prescaler) << k_cfg1_mbr_shift);
    const std::uint32_t dsize =
        (config.data_size == hal::spi_data_size::bits16) ? k_dsize_16 : k_dsize_8;
    cfg1 |= dsize << k_cfg1_dsize_shift;

    std::uint32_t cfg2 = k_cfg2_ssm;
    if (config.master)
    {
        cfg2 |= k_cfg2_master;
    }
    if (config.bit_order == hal::spi_bit_order::lsb_first)
    {
        cfg2 |= k_cfg2_lsbfirst;
    }
    if (config.mode == hal::spi_mode::mode1 || config.mode == hal::spi_mode::mode3)
    {
        cfg2 |= k_cfg2_cpha;
    }
    if (config.mode == hal::spi_mode::mode2 || config.mode == hal::spi_mode::mode3)
    {
        cfg2 |= k_cfg2_cpol;
    }

    m_env->bus->write32(base, k_cfg1, cfg1);
    m_env->bus->write32(base, k_cfg2, cfg2);
    // RM0433 §50.11.1: SSI is the internal NSS level when SSM = 1. Keep it inactive.
    m_env->bus->write32(base, k_cr1, k_cr1_ssi);
    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now)
        {
            [[maybe_unused]] const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        }
        return hal::error::k_io;
    }

    m_state[idx].ready = true;
    m_state[idx].master = config.master;
    m_state[idx].data_size = config.data_size;
    return hal::error::k_ok;
}

std::int32_t stm32_spi_h7::deinit(hal::spi_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_env->bus->clear_bits32(m_desc->instances[idx].base, k_cr1, k_cr1_spe);
    m_state[idx].ready = false;
    if (m_ownership != nullptr)
    {
        [[maybe_unused]] const std::int32_t rel = m_ownership->release(idx, m_owner_id);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_spi_h7::transfer(hal::spi_id id, const std::uint8_t* tx_data,
                                    std::uint8_t* rx_data, std::size_t length,
                                    std::uint32_t max_polls) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        tx_data == nullptr || rx_data == nullptr || length == 0U || length > 65535U)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    const bool wide = m_state[idx].data_size == hal::spi_data_size::bits16;
    if (wide && (length % 2U) != 0U)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    const std::uint32_t frames =
        wide ? static_cast<std::uint32_t>(length / 2U) : static_cast<std::uint32_t>(length);
    m_env->bus->clear_bus_fault();
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    m_env->bus->write32(base, k_cr2, frames);
    m_env->bus->write32(base, k_ifcr,
                        k_ifcr_eotc | k_ifcr_udrc | k_ifcr_ovrc | k_ifcr_modfc | k_ifcr_suspc);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    if (m_state[idx].master)
    {
        // RM0433 §50.4.10: the master transfer starts when CSTART is set and TXFIFO has data.
        m_env->bus->set_bits32(base, k_cr1, k_cr1_cstart);
    }

    std::size_t offset = 0U;
    for (std::uint32_t frame = 0U; frame < frames; ++frame)
    {
        const std::int32_t tx_rc =
            core::wait_register_bits(*m_env->bus, base, k_sr, k_sr_txp | k_sr_faults, k_sr_txp,
                                     *m_env->clock, 100000U, max_polls);
        if (tx_rc != hal::error::k_ok)
        {
            m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
            return tx_rc == hal::error::k_timed_out ? tx_rc : hal::error::k_io;
        }
        if (wide)
        {
            const std::uint16_t word = static_cast<std::uint16_t>(
                tx_data[offset] | (static_cast<std::uint16_t>(tx_data[offset + 1U]) << 8U));
            m_env->bus->write16(base, k_txdr, word);
        }
        else
        {
            m_env->bus->write8(base, k_txdr, tx_data[offset]);
        }

        const std::int32_t rx_rc =
            core::wait_register_bits(*m_env->bus, base, k_sr, k_sr_rxp | k_sr_faults, k_sr_rxp,
                                     *m_env->clock, 100000U, max_polls);
        if (rx_rc != hal::error::k_ok)
        {
            m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
            return rx_rc == hal::error::k_timed_out ? rx_rc : hal::error::k_io;
        }
        if (wide)
        {
            const std::uint16_t word = m_env->bus->read16(base, k_rxdr);
            rx_data[offset] = static_cast<std::uint8_t>(word & 0xFFU);
            rx_data[offset + 1U] = static_cast<std::uint8_t>((word >> 8U) & 0xFFU);
            offset += 2U;
        }
        else
        {
            rx_data[offset] = m_env->bus->read8(base, k_rxdr);
            offset += 1U;
        }
    }

    if (m_state[idx].master)
    {
        const std::int32_t eot_rc =
            core::wait_register_bits(*m_env->bus, base, k_sr, k_sr_eot | k_sr_faults, k_sr_eot,
                                     *m_env->clock, 100000U, max_polls);
        if (eot_rc != hal::error::k_ok)
        {
            m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
            return eot_rc == hal::error::k_timed_out ? eot_rc : hal::error::k_io;
        }
    }
    m_env->bus->write32(base, k_ifcr, k_ifcr_eotc);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::uint8_t stm32_spi_h7::transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept
{
    std::uint8_t rx = 0U;
    [[maybe_unused]] const std::int32_t rc = transfer(id, &tx_byte, &rx, 1U);
    return rx;
}

std::int32_t stm32_spi_h7::transfer_async(hal::spi_id id, const std::uint8_t*, std::uint8_t*,
                                          std::size_t, hal::spi_callback_fn callback,
                                          void* arg) noexcept
{
    if (callback != nullptr)
    {
        callback(arg);
    }
    (void)id;
    return hal::error::k_no_sys;
}

std::int32_t stm32_spi_h7::transfer_dma(hal::spi_id, const std::uint8_t*, std::uint8_t*,
                                        std::size_t, std::uint32_t) noexcept
{
    // SPI DMA requests are published as k_h7_dmamux_spi*_rx/tx. The combined FIFO DMA
    // sequence (RXDMAEN/TXDMAEN, RM0433 §50.4.14) is not wired into this class yet.
    return hal::error::k_no_sys;
}

} // namespace hephaestus::drivers
