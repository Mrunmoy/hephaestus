// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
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
constexpr std::uint32_t k_cfg1_rxdmaen = 1U << 14U;
constexpr std::uint32_t k_cfg1_txdmaen = 1U << 15U;
constexpr std::uint32_t k_cfg1_mbr_shift = 28U;
constexpr std::uint32_t k_dsize_8 = 7U;
constexpr std::uint32_t k_dsize_16 = 15U;

constexpr std::uint32_t k_cfg2_master = 1U << 22U;
constexpr std::uint32_t k_cfg2_lsbfirst = 1U << 23U;
constexpr std::uint32_t k_cfg2_cpha = 1U << 24U;
constexpr std::uint32_t k_cfg2_cpol = 1U << 25U;
constexpr std::uint32_t k_cfg2_ssm = 1U << 26U;
constexpr std::uint32_t k_cfg2_ssoe = 1U << 29U;

constexpr std::uint32_t k_ier = 0x10U;
constexpr std::uint32_t k_ier_rxpie = 1U << 0U;
constexpr std::uint32_t k_ier_txpie = 1U << 1U;
constexpr std::uint32_t k_ier_eotie = 1U << 3U;
constexpr std::uint32_t k_ier_ovrie = 1U << 6U;
constexpr std::uint32_t k_ier_modfie = 1U << 9U;
constexpr std::uint8_t k_spi_nvic_priority = 0x80U;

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

// RM0433 §2.3 / vector table. SPI6 DMA is DMAMUX2/BDMA and stays unsupported.
const stm32_spi_h7_descriptor k_stm32h743_spi_desc{{{
    {0x40013000U, 35U, hal::dma_controller::dma2, hal::dma_stream::stream0,
     hal::dma_stream::stream3, k_h7_dmamux_spi1_rx, k_h7_dmamux_spi1_tx, true},
    {0x40003800U, 36U, hal::dma_controller::dma1, hal::dma_stream::stream3,
     hal::dma_stream::stream4, k_h7_dmamux_spi2_rx, k_h7_dmamux_spi2_tx, true},
    {0x40003C00U, 51U, hal::dma_controller::dma1, hal::dma_stream::stream0,
     hal::dma_stream::stream5, k_h7_dmamux_spi3_rx, k_h7_dmamux_spi3_tx, true},
    {0x40013400U, 84U, hal::dma_controller::dma2, hal::dma_stream::stream1,
     hal::dma_stream::stream2, k_h7_dmamux_spi4_rx, k_h7_dmamux_spi4_tx, true},
    {0x40015000U, 85U, hal::dma_controller::dma1, hal::dma_stream::stream6,
     hal::dma_stream::stream7, k_h7_dmamux_spi5_rx, k_h7_dmamux_spi5_tx, true},
    {0x58001400U, 86U, hal::dma_controller::dma2, hal::dma_stream::stream0,
     hal::dma_stream::stream0, 0U, 0U, false},
}}};

stm32_spi_h7::stm32_spi_h7(const stm32_spi_h7_descriptor& desc, core::environment& env,
                           stm32_dma_v2* dma, core::ownership_registry* ownership,
                           std::uint32_t owner_id, stm32h7_bdma* bdma) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_dma(dma)
    , m_bdma(bdma)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_spi_h7::valid_id(hal::spi_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < k_instance_count;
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
            const std::int32_t rel = m_ownership->release(idx, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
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

    // RM0433 §50.11.4: SSM is software NSS. Master hardware NSS drives the pin via SSOE.
    std::uint32_t cfg2 = 0U;
    std::uint32_t cr1 = 0U;
    if (config.software_nss)
    {
        cfg2 |= k_cfg2_ssm;
        cr1 |= k_cr1_ssi;
    }
    else if (config.master)
    {
        cfg2 |= k_cfg2_ssoe;
    }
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
    m_env->bus->write32(base, k_cr1, cr1);
    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now)
        {
            const std::int32_t rel = m_ownership->release(idx, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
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
        const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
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

void stm32_spi_h7::finish_async(std::size_t idx, std::int32_t status) noexcept
{
    async_state& st = m_async[idx];
    st.status = status;
    st.active = false;
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->write32(base, k_ier, 0U);
    m_env->bus->write32(base, k_ifcr, k_ifcr_eotc | k_ifcr_ovrc | k_ifcr_modfc);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    hal::spi_callback_fn cb = st.callback;
    void* arg = st.arg;
    st.callback = nullptr;
    st.arg = nullptr;
    if (cb != nullptr)
    {
        cb(arg);
    }
}

std::int32_t stm32_spi_h7::transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                          std::uint8_t* rx_data, std::size_t length,
                                          hal::spi_callback_fn callback, void* arg) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        m_env->irqs == nullptr || tx_data == nullptr || rx_data == nullptr || length == 0U ||
        length > 65535U)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready || m_async[idx].active)
    {
        return m_async[idx].active ? hal::error::k_busy : hal::error::k_invalid;
    }
    const bool wide = m_state[idx].data_size == hal::spi_data_size::bits16;
    if (wide && (length % 2U) != 0U)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    const std::uint32_t frames =
        wide ? static_cast<std::uint32_t>(length / 2U) : static_cast<std::uint32_t>(length);
    async_state& st = m_async[idx];
    st.tx = tx_data;
    st.rx = rx_data;
    st.length = length;
    st.tx_index = 0U;
    st.rx_index = 0U;
    st.callback = callback;
    st.arg = arg;
    st.status = hal::error::k_ok;
    st.active = true;

    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    m_env->bus->write32(base, k_cr2, frames);
    m_env->bus->write32(base, k_ifcr, k_ifcr_eotc | k_ifcr_ovrc | k_ifcr_modfc);
    m_env->bus->write32(base, k_ier,
                        k_ier_rxpie | k_ier_txpie | k_ier_eotie | k_ier_ovrie | k_ier_modfie);
    m_env->irqs->enable_line(m_desc->instances[idx].irqn, k_spi_nvic_priority);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    if (m_state[idx].master)
    {
        m_env->bus->set_bits32(base, k_cr1, k_cr1_cstart);
    }
    if (m_env->bus->had_bus_fault())
    {
        st.active = false;
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

void stm32_spi_h7::on_dma_rx(void* arg, std::uint8_t flags) noexcept
{
    auto* scratch = static_cast<dma_scratch*>(arg);
    if (scratch != nullptr)
    {
        scratch->rx_flags = static_cast<std::uint8_t>(scratch->rx_flags | flags);
    }
}

void stm32_spi_h7::on_dma_tx(void* arg, std::uint8_t flags) noexcept
{
    auto* scratch = static_cast<dma_scratch*>(arg);
    if (scratch != nullptr)
    {
        scratch->tx_flags = static_cast<std::uint8_t>(scratch->tx_flags | flags);
    }
}

std::int32_t stm32_spi_h7::transfer_dma(hal::spi_id id, const std::uint8_t* tx_data,
                                        std::uint8_t* rx_data, std::size_t length,
                                        std::uint32_t timeout_loops) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        length == 0U || length > 65535U || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    if (!m_desc->instances[idx].dma_supported)
    {
        return transfer_bdma(idx, tx_data, rx_data, length, timeout_loops);
    }
    if (m_dma == nullptr)
    {
        return hal::error::k_no_sys;
    }
    const bool wide = m_state[idx].data_size == hal::spi_data_size::bits16;
    if (wide && (length % 2U) != 0U)
    {
        return hal::error::k_invalid;
    }

    const stm32_spi_h7_instance& inst = m_desc->instances[idx];
    const std::uintptr_t base = inst.base;
    dma_scratch& scratch = m_dma_scratch[idx];
    scratch.rx_flags = 0U;
    scratch.tx_flags = 0U;
    scratch.dummy_tx = 0xFFU;
    std::uint8_t* const rx_target = (rx_data != nullptr) ? rx_data : &scratch.dummy_rx;
    const std::uint8_t* const tx_source = (tx_data != nullptr) ? tx_data : &scratch.dummy_tx;
    const auto width = wide ? hal::dma_data_size::half_word : hal::dma_data_size::byte;
    const auto count = static_cast<std::uint16_t>(wide ? (length / 2U) : length);

    hal::dma_config rx_cfg{};
    rx_cfg.controller = inst.dma_ctrl;
    rx_cfg.stream = inst.rx_stream;
    rx_cfg.channel = hal::dma_channel::channel0;
    rx_cfg.direction = hal::dma_direction::periph_to_memory;
    rx_cfg.peripheral_size = width;
    rx_cfg.memory_size = width;
    rx_cfg.memory_increment = (rx_data != nullptr);
    rx_cfg.dmamux_request = inst.rx_request;
    const std::int32_t rx_init = m_dma->init_stream(rx_cfg);
    if (rx_init != hal::error::k_ok)
    {
        return rx_init;
    }
    hal::dma_config tx_cfg{};
    tx_cfg.controller = inst.dma_ctrl;
    tx_cfg.stream = inst.tx_stream;
    tx_cfg.channel = hal::dma_channel::channel0;
    tx_cfg.direction = hal::dma_direction::memory_to_periph;
    tx_cfg.peripheral_size = width;
    tx_cfg.memory_size = width;
    tx_cfg.memory_increment = (tx_data != nullptr);
    tx_cfg.dmamux_request = inst.tx_request;
    const std::int32_t tx_init = m_dma->init_stream(tx_cfg);
    if (tx_init != hal::error::k_ok)
    {
        return tx_init;
    }

    const std::uintptr_t dr = base + k_txdr;
    const std::uintptr_t rxdr = base + k_rxdr;
    const std::int32_t rx_start = m_dma->start_transfer(inst.dma_ctrl, inst.rx_stream, rxdr,
                                                        reinterpret_cast<std::uintptr_t>(rx_target),
                                                        count, &stm32_spi_h7::on_dma_rx, &scratch);
    if (rx_start != hal::error::k_ok)
    {
        return rx_start;
    }
    const std::int32_t tx_start = m_dma->start_transfer(inst.dma_ctrl, inst.tx_stream, dr,
                                                        reinterpret_cast<std::uintptr_t>(tx_source),
                                                        count, &stm32_spi_h7::on_dma_tx, &scratch);
    if (tx_start != hal::error::k_ok)
    {
        const std::int32_t stop_rx = m_dma->stop_stream(inst.dma_ctrl, inst.rx_stream);
        if (stop_rx != hal::error::k_ok)
        {
            return stop_rx;
        }
        return tx_start;
    }

    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    m_env->bus->write32(base, k_cr2, count);
    m_env->bus->set_bits32(base, k_cfg1, k_cfg1_rxdmaen | k_cfg1_txdmaen);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    if (m_state[idx].master)
    {
        m_env->bus->set_bits32(base, k_cr1, k_cr1_cstart);
    }

    std::int32_t result = hal::error::k_timed_out;
    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        const bool rx_busy = m_dma->is_busy(inst.dma_ctrl, inst.rx_stream);
        const bool tx_busy = m_dma->is_busy(inst.dma_ctrl, inst.tx_stream);
        const std::uint32_t sr = m_env->bus->read32(base, k_sr);
        if (((scratch.rx_flags | scratch.tx_flags) & hal::k_dma_flag_error) != 0U ||
            (sr & k_sr_faults) != 0U)
        {
            result = hal::error::k_io;
            break;
        }
        if (!rx_busy && !tx_busy && (sr & k_sr_eot) != 0U)
        {
            result = hal::error::k_ok;
            break;
        }
    }

    m_env->bus->clear_bits32(base, k_cfg1, k_cfg1_rxdmaen | k_cfg1_txdmaen);
    m_env->bus->write32(base, k_ifcr, k_ifcr_eotc);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    const std::int32_t stop_rx = m_dma->stop_stream(inst.dma_ctrl, inst.rx_stream);
    const std::int32_t stop_tx = m_dma->stop_stream(inst.dma_ctrl, inst.tx_stream);
    if (stop_rx == hal::error::k_device_owned || stop_tx == hal::error::k_device_owned)
    {
        return hal::error::k_device_owned;
    }
    if (stop_rx != hal::error::k_ok || stop_tx != hal::error::k_ok)
    {
        return result == hal::error::k_ok ? hal::error::k_io : result;
    }
    if (result == hal::error::k_ok && rx_data != nullptr && m_env->cache != nullptr &&
        m_env->allows_privileged_cache_ops())
    {
        m_env->cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(rx_data), length);
    }
    return result;
}

std::int32_t stm32_spi_h7::transfer_bdma(std::size_t idx, const std::uint8_t* tx_data,
                                         std::uint8_t* rx_data, std::size_t length,
                                         std::uint32_t timeout_loops) noexcept
{
    if (m_bdma == nullptr || idx != 5U || m_state[idx].data_size != hal::spi_data_size::bits8)
    {
        return hal::error::k_no_sys;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    m_dma_scratch[idx].dummy_tx = 0xFFU;
    const std::uint8_t* tx_source = tx_data != nullptr ? tx_data : &m_dma_scratch[idx].dummy_tx;
    std::uint8_t* rx_target = rx_data != nullptr ? rx_data : &m_dma_scratch[idx].dummy_rx;
    const auto count = static_cast<std::uint16_t>(length);

    const std::int32_t rx_arm =
        m_bdma->arm(0U, k_bdma_req_spi6_rx, base + k_rxdr,
                    reinterpret_cast<std::uintptr_t>(rx_target), count, false, rx_data != nullptr);
    if (rx_arm != hal::error::k_ok)
    {
        return rx_arm;
    }
    const std::int32_t tx_arm =
        m_bdma->arm(1U, k_bdma_req_spi6_tx, base + k_txdr,
                    reinterpret_cast<std::uintptr_t>(tx_source), count, true, tx_data != nullptr);
    if (tx_arm != hal::error::k_ok)
    {
        const std::int32_t rel = m_bdma->stop(0U);
        return hal::error::device_retains_buffer(rel) ? rel : tx_arm;
    }

    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    m_env->bus->write32(base, k_cr2, count);
    m_env->bus->set_bits32(base, k_cfg1, k_cfg1_rxdmaen | k_cfg1_txdmaen);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    if (m_state[idx].master)
    {
        m_env->bus->set_bits32(base, k_cr1, k_cr1_cstart);
    }

    const std::int32_t rx_wait = m_bdma->wait(0U, timeout_loops);
    const std::int32_t tx_wait = m_bdma->wait(1U, timeout_loops);
    std::int32_t result = hal::error::k_ok;
    if (rx_wait != hal::error::k_ok)
    {
        result = rx_wait;
    }
    else if (tx_wait != hal::error::k_ok)
    {
        result = tx_wait;
    }
    else if ((m_env->bus->read32(base, k_sr) & (k_sr_eot | k_sr_faults)) != k_sr_eot)
    {
        result = ((m_env->bus->read32(base, k_sr) & k_sr_faults) != 0U) ? hal::error::k_io
                                                                        : hal::error::k_timed_out;
    }

    m_env->bus->clear_bits32(base, k_cfg1, k_cfg1_rxdmaen | k_cfg1_txdmaen);
    m_env->bus->write32(base, k_ifcr, k_ifcr_eotc);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    const std::int32_t rel_rx = m_bdma->stop(0U);
    const std::int32_t rel_tx = m_bdma->stop(1U);
    if (hal::error::device_retains_buffer(rel_rx))
    {
        return rel_rx;
    }
    if (hal::error::device_retains_buffer(rel_tx))
    {
        return rel_tx;
    }
    return result;
}

std::int32_t stm32_spi_h7::slave_rx_interrupt_enable(hal::spi_id id,
                                                     hal::spi_slave_rx_callback_fn callback,
                                                     void* arg) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        m_env->irqs == nullptr || callback == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready || m_state[idx].master)
    {
        return hal::error::k_invalid;
    }
    m_slave[idx].callback = callback;
    m_slave[idx].arg = arg;
    m_slave[idx].active = true;
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->irqs->enable_line(m_desc->instances[idx].irqn, k_spi_nvic_priority);
    m_env->bus->write32(base, k_ier, k_ier_rxpie | k_ier_ovrie);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_spi_h7::slave_rx_interrupt_disable(hal::spi_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_env->bus->write32(m_desc->instances[idx].base, k_ier, 0U);
    m_slave[idx].active = false;
    m_slave[idx].callback = nullptr;
    return hal::error::k_ok;
}

std::int32_t stm32_spi_h7::slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_state[index_of(id)].ready)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->write8(m_desc->instances[index_of(id)].base, k_txdr, value);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void stm32_spi_h7::handle_irq(std::uint8_t index) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || index >= k_instance_count)
    {
        return;
    }
    const std::uintptr_t base = m_desc->instances[index].base;
    const std::uint32_t sr = m_env->bus->read32(base, k_sr);
    if ((sr & k_sr_faults) != 0U)
    {
        if (m_async[index].active)
        {
            finish_async(index, hal::error::k_io);
        }
        else
        {
            m_env->bus->write32(base, k_ifcr, k_ifcr_ovrc | k_ifcr_modfc | k_ifcr_udrc);
        }
        return;
    }

    const bool wide = m_state[index].data_size == hal::spi_data_size::bits16;
    async_state& st = m_async[index];
    if (st.active)
    {
        // Drain RX before the next TX write. A hooked RXDR would otherwise be overwritten.
        if ((sr & k_sr_rxp) != 0U && st.rx_index < st.length)
        {
            if (wide)
            {
                const std::uint16_t word = m_env->bus->read16(base, k_rxdr);
                st.rx[st.rx_index] = static_cast<std::uint8_t>(word & 0xFFU);
                st.rx[st.rx_index + 1U] = static_cast<std::uint8_t>((word >> 8U) & 0xFFU);
                st.rx_index += 2U;
            }
            else
            {
                st.rx[st.rx_index] = m_env->bus->read8(base, k_rxdr);
                st.rx_index += 1U;
            }
        }
        if ((sr & k_sr_txp) != 0U && st.tx_index < st.length)
        {
            if (wide)
            {
                const std::uint16_t word = static_cast<std::uint16_t>(
                    st.tx[st.tx_index] |
                    (static_cast<std::uint16_t>(st.tx[st.tx_index + 1U]) << 8U));
                m_env->bus->write16(base, k_txdr, word);
                st.tx_index += 2U;
            }
            else
            {
                m_env->bus->write8(base, k_txdr, st.tx[st.tx_index]);
                st.tx_index += 1U;
            }
        }
        if ((sr & k_sr_eot) != 0U && st.rx_index >= st.length)
        {
            finish_async(index, hal::error::k_ok);
        }
        return;
    }

    if (m_slave[index].active && (sr & k_sr_rxp) != 0U && m_slave[index].callback != nullptr)
    {
        const std::uint8_t byte = m_env->bus->read8(base, k_rxdr);
        m_slave[index].callback(m_slave[index].arg, byte);
    }
}

std::int32_t stm32_spi_h7::last_async_status(hal::spi_id id) const noexcept
{
    if (!valid_id(id))
    {
        return hal::error::k_invalid;
    }
    return m_async[index_of(id)].status;
}

} // namespace hephaestus::drivers
