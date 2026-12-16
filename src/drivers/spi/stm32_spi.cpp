// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/spi_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── STM32 SPI v1 registers (RM0033 §25 / RM0090 §28) ─────────
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_cr2 = 0x04U;
constexpr std::uint32_t k_sr = 0x08U;
constexpr std::uint32_t k_dr = 0x0CU;
constexpr std::uint32_t k_i2scfgr = 0x1CU;

constexpr std::uint32_t k_cr1_cpha = 1U << 0U;
constexpr std::uint32_t k_cr1_cpol = 1U << 1U;
constexpr std::uint32_t k_cr1_mstr = 1U << 2U;
constexpr std::uint32_t k_cr1_br_shift = 3U;
constexpr std::uint32_t k_cr1_spe = 1U << 6U;
constexpr std::uint32_t k_cr1_lsb_first = 1U << 7U;
constexpr std::uint32_t k_cr1_ssi = 1U << 8U;
constexpr std::uint32_t k_cr1_ssm = 1U << 9U;
constexpr std::uint32_t k_cr1_dff = 1U << 11U;

constexpr std::uint32_t k_cr2_rxdmaen = 1U << 0U;
constexpr std::uint32_t k_cr2_txdmaen = 1U << 1U;
constexpr std::uint32_t k_cr2_errie = 1U << 5U;
constexpr std::uint32_t k_cr2_rxneie = 1U << 6U;
constexpr std::uint32_t k_cr2_txeie = 1U << 7U;
// RM0385 §32.7.2: DS[3:0] is the frame size minus one; FRXTH sets RXNE at 8 bits.
constexpr std::uint32_t k_cr2_ds_shift = 8U;
constexpr std::uint32_t k_cr2_frxth = 1U << 12U;

constexpr std::uint32_t k_sr_rxne = 1U << 0U;
constexpr std::uint32_t k_sr_txe = 1U << 1U;
constexpr std::uint32_t k_sr_ovr = 1U << 6U;
constexpr std::uint32_t k_sr_bsy = 1U << 7U;

constexpr std::uint32_t k_i2scfgr_i2smod = 1U << 11U;
constexpr std::uint8_t k_spi_nvic_priority = 0x80U;

// RM0090 Tables 43-44 & RM0033 Tables 21-22 SPI -> DMA stream mapping.
constexpr std::array<stm32_spi_instance_desc, k_stm32_spi_max_instances> k_stm32_spi_instances{{
    {0x40013000U, 35U, hal::dma_controller::dma2, hal::dma_stream::stream0,
     hal::dma_channel::channel3, hal::dma_stream::stream3, hal::dma_channel::channel3},
    {0x40003800U, 36U, hal::dma_controller::dma1, hal::dma_stream::stream3,
     hal::dma_channel::channel0, hal::dma_stream::stream4, hal::dma_channel::channel0},
    {0x40003C00U, 51U, hal::dma_controller::dma1, hal::dma_stream::stream0,
     hal::dma_channel::channel0, hal::dma_stream::stream5, hal::dma_channel::channel0},
}};

// RM0385 Tables 25-26 and §2.2.2. SPI1..SPI3 keep the F4 bases, IRQs, and DMA map. SPI4..SPI6
// are on APB2 with IRQs 84, 85, 86.
constexpr std::array<stm32_spi_instance_desc, k_stm32_spi_max_instances> k_stm32f7_spi_instances{{
    {0x40013000U, 35U, hal::dma_controller::dma2, hal::dma_stream::stream0,
     hal::dma_channel::channel3, hal::dma_stream::stream3, hal::dma_channel::channel3},
    {0x40003800U, 36U, hal::dma_controller::dma1, hal::dma_stream::stream3,
     hal::dma_channel::channel0, hal::dma_stream::stream4, hal::dma_channel::channel0},
    {0x40003C00U, 51U, hal::dma_controller::dma1, hal::dma_stream::stream0,
     hal::dma_channel::channel0, hal::dma_stream::stream5, hal::dma_channel::channel0},
    {0x40013400U, 84U, hal::dma_controller::dma2, hal::dma_stream::stream0,
     hal::dma_channel::channel4, hal::dma_stream::stream1, hal::dma_channel::channel4},
    {0x40015000U, 85U, hal::dma_controller::dma2, hal::dma_stream::stream3,
     hal::dma_channel::channel2, hal::dma_stream::stream4, hal::dma_channel::channel2},
    {0x40015400U, 86U, hal::dma_controller::dma2, hal::dma_stream::stream6,
     hal::dma_channel::channel1, hal::dma_stream::stream5, hal::dma_channel::channel1},
}};

} // namespace

const stm32_spi_descriptor k_stm32f207_spi_desc{k_stm32_spi_instances, 3U, stm32_spi_ip::v1_f2_f4};
const stm32_spi_descriptor k_stm32f407_spi_desc{k_stm32_spi_instances, 3U, stm32_spi_ip::v1_f2_f4};
const stm32_spi_descriptor k_stm32f746_spi_desc{k_stm32f7_spi_instances, 6U, stm32_spi_ip::v2_f7};

stm32_spi::stm32_spi(const stm32_spi_descriptor& desc, core::environment& env, stm32_dma_v2* dma,
                     core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_dma(dma)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_spi::valid_id(hal::spi_id id) const noexcept
{
    const std::uint8_t count =
        (m_desc != nullptr && m_desc->instance_count <= k_stm32_spi_max_instances)
            ? m_desc->instance_count
            : 0U;
    return static_cast<std::uint8_t>(id) < count;
}

bool stm32_spi::is_v2() const noexcept
{
    return m_desc != nullptr && m_desc->ip == stm32_spi_ip::v2_f7;
}

std::uint32_t stm32_spi::cr2_format(std::size_t idx) const noexcept
{
    if (!is_v2())
    {
        return 0U;
    }
    // An 8-bit frame needs FRXTH so RXNE rises per byte, not per 16-bit FIFO level.
    return m_bits16[idx] ? (15U << k_cr2_ds_shift) : ((7U << k_cr2_ds_shift) | k_cr2_frxth);
}

void stm32_spi::write_dr(std::size_t idx, std::uintptr_t base, std::uint8_t value) noexcept
{
    if (!is_v2())
    {
        m_env->bus->write32(base, k_dr, value);
        return;
    }
    // RM0385 §32.5.9: a 16-bit access with an 8-bit frame packs two frames into the TXFIFO.
    if (m_bits16[idx])
    {
        m_env->bus->write16(base, k_dr, value);
    }
    else
    {
        m_env->bus->write8(base, k_dr, value);
    }
}

std::uint8_t stm32_spi::read_dr(std::size_t idx, std::uintptr_t base) noexcept
{
    if (!is_v2())
    {
        return static_cast<std::uint8_t>(m_env->bus->read32(base, k_dr) & 0xFFU);
    }
    if (m_bits16[idx])
    {
        return static_cast<std::uint8_t>(m_env->bus->read16(base, k_dr) & 0xFFU);
    }
    return m_env->bus->read8(base, k_dr);
}

void stm32_spi::on_dma_rx(void* arg, std::uint8_t flags) noexcept
{
    if (arg == nullptr)
    {
        return;
    }
    auto* const scratch = static_cast<dma_scratch*>(arg);
    scratch->rx_flags = flags;
    scratch->rx_done = true;
}

void stm32_spi::on_dma_tx(void* arg, std::uint8_t flags) noexcept
{
    if (arg == nullptr)
    {
        return;
    }
    auto* const scratch = static_cast<dma_scratch*>(arg);
    scratch->tx_flags = flags;
    scratch->tx_done = true;
}

std::int32_t stm32_spi::init(const hal::spi_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }

    const auto idx = static_cast<std::size_t>(config.id);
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
        if (acquired_now && m_ownership != nullptr)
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

    std::uint32_t cr1 = 0U;
    if (config.mode == hal::spi_mode::mode1 || config.mode == hal::spi_mode::mode3)
    {
        cr1 |= k_cr1_cpha;
    }
    if (config.mode == hal::spi_mode::mode2 || config.mode == hal::spi_mode::mode3)
    {
        cr1 |= k_cr1_cpol;
    }
    if (config.master)
    {
        cr1 |= k_cr1_mstr;
    }
    cr1 |= (static_cast<std::uint32_t>(config.prescaler) & 0x7U) << k_cr1_br_shift;
    const bool bits16 = (config.data_size == hal::spi_data_size::bits16);
    if (bits16 && !is_v2())
    {
        cr1 |= k_cr1_dff;
    }
    m_bits16[idx] = bits16;
    if (config.bit_order == hal::spi_bit_order::lsb_first)
    {
        cr1 |= k_cr1_lsb_first;
    }
    if (config.software_nss)
    {
        cr1 |= k_cr1_ssm;
        if (config.master)
        {
            cr1 |= k_cr1_ssi;
        }
    }

    m_env->bus->write32(base, k_cr1, cr1);
    m_env->bus->write32(base, k_cr2, cr2_format(idx));
    m_env->bus->clear_bits32(base, k_i2scfgr, k_i2scfgr_i2smod);
    if (config.master)
    {
        m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    }

    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(idx, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_io;
    }

    m_overruns[idx] = 0U;
    m_initialized[idx] = true;
    return hal::error::k_ok;
}

std::int32_t stm32_spi::deinit(hal::spi_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::size_t>(id);
    if (m_ownership != nullptr && m_ownership->verify_owner(idx, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->write32(base, k_cr2, cr2_format(idx));
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_spe);
    m_env->irqs->disable_line(m_desc->instances[idx].irqn);
    m_async[idx] = async_state{};
    m_slave[idx] = slave_state{};
    m_initialized[idx] = false;
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_spi::transfer(hal::spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                                 std::size_t length, std::uint64_t timeout_us,
                                 std::uint32_t max_polls) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();

    for (std::size_t i = 0U; i < length; ++i)
    {
        const std::int32_t tx_rc = core::wait_register_bits(
            *m_env->bus, base, k_sr, k_sr_txe, k_sr_txe, *m_env->clock, timeout_us, max_polls);
        if (tx_rc != hal::error::k_ok)
        {
            return tx_rc;
        }
        const std::uint8_t out_b = (tx_data != nullptr) ? tx_data[i] : 0xFFU;
        write_dr(idx, base, out_b);

        const std::int32_t rx_rc = core::wait_register_bits(
            *m_env->bus, base, k_sr, k_sr_rxne, k_sr_rxne, *m_env->clock, timeout_us, max_polls);
        if (rx_rc != hal::error::k_ok)
        {
            return rx_rc;
        }
        const std::uint32_t sr = m_env->bus->read32(base, k_sr);
        if ((sr & k_sr_ovr) != 0U)
        {
            ++m_overruns[idx];
        }
        const std::uint8_t in_b = read_dr(idx, base);
        if (rx_data != nullptr)
        {
            rx_data[i] = in_b;
        }
    }

    // RM0090 §28.3.8 / ES0182 §2.12.1: confirm TXE=1 before polling BSY=0.
    const std::int32_t txe_end = core::wait_register_bits(
        *m_env->bus, base, k_sr, k_sr_txe, k_sr_txe, *m_env->clock, timeout_us, max_polls);
    if (txe_end != hal::error::k_ok)
    {
        return txe_end;
    }
    return core::wait_register_bits(*m_env->bus, base, k_sr, k_sr_bsy, 0U, *m_env->clock,
                                    timeout_us, max_polls);
}

std::uint8_t stm32_spi::transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept
{
    std::uint8_t rx = 0U;
    if (transfer(id, &tx_byte, &rx, 1U) != hal::error::k_ok)
    {
        return 0U;
    }
    return rx;
}

std::int32_t stm32_spi::transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                       std::uint8_t* rx_data, std::size_t length,
                                       hal::spi_callback_fn callback, void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        length == 0U)
    {
        if (callback != nullptr && (!valid_id(id)))
        {
            callback(arg);
        }
        return hal::error::k_invalid;
    }

    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;

    const core::irq_lock_guard lock(*m_env->irq_guard);
    if (m_async[idx].active)
    {
        return hal::error::k_busy;
    }

    async_state& st = m_async[idx];
    st.tx_buf = tx_data;
    st.rx_buf = rx_data;
    st.length = length;
    st.tx_index = 0U;
    st.rx_index = 0U;
    st.callback = callback;
    st.arg = arg;
    st.active = true;

    m_env->irqs->enable_line(m_desc->instances[idx].irqn, k_spi_nvic_priority);
    m_env->bus->set_bits32(base, k_cr2, k_cr2_rxneie | k_cr2_txeie | k_cr2_errie);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_spi::transfer_dma(hal::spi_id id, const std::uint8_t* tx_data,
                                     std::uint8_t* rx_data, std::size_t length,
                                     std::uint32_t timeout_loops) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        length == 0U || length > 65535U || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }
    if (m_dma == nullptr)
    {
        return hal::error::k_no_sys;
    }

    const auto idx = static_cast<std::size_t>(id);
    // Byte DMA into an F7 16-bit frame would pack two bytes per frame (RM0385 §32.5.9).
    if (is_v2() && m_bits16[idx])
    {
        return hal::error::k_no_sys;
    }
    const stm32_spi_instance_desc& inst = m_desc->instances[idx];
    const std::uintptr_t base = inst.base;
    dma_scratch& scratch = m_dma_scratch[idx];
    scratch.dummy_tx.bytes[0] = 0xFFU;
    scratch.dummy_rx.bytes[0] = 0U;
    scratch.rx_flags = 0U;
    scratch.tx_flags = 0U;
    scratch.rx_done = false;
    scratch.tx_done = false;

    std::uint8_t* const rx_target = (rx_data != nullptr) ? rx_data : &scratch.dummy_rx.bytes[0];
    const std::uint8_t* const tx_source =
        (tx_data != nullptr) ? tx_data : &scratch.dummy_tx.bytes[0];

    hal::dma_config rx_cfg{};
    rx_cfg.controller = inst.dma_ctrl;
    rx_cfg.stream = inst.rx_stream;
    rx_cfg.channel = inst.rx_channel;
    rx_cfg.direction = hal::dma_direction::periph_to_memory;
    rx_cfg.peripheral_size = hal::dma_data_size::byte;
    rx_cfg.memory_size = hal::dma_data_size::byte;
    rx_cfg.peripheral_increment = false;
    rx_cfg.memory_increment = (rx_data != nullptr);
    rx_cfg.priority = hal::dma_priority::very_high;
    const std::int32_t rx_init_rc = m_dma->init_stream(rx_cfg);
    if (rx_init_rc != hal::error::k_ok)
    {
        return rx_init_rc;
    }

    hal::dma_config tx_cfg{};
    tx_cfg.controller = inst.dma_ctrl;
    tx_cfg.stream = inst.tx_stream;
    tx_cfg.channel = inst.tx_channel;
    tx_cfg.direction = hal::dma_direction::memory_to_periph;
    tx_cfg.peripheral_size = hal::dma_data_size::byte;
    tx_cfg.memory_size = hal::dma_data_size::byte;
    tx_cfg.peripheral_increment = false;
    tx_cfg.memory_increment = (tx_data != nullptr);
    tx_cfg.priority = hal::dma_priority::very_high;
    const std::int32_t tx_init_rc = m_dma->init_stream(tx_cfg);
    if (tx_init_rc != hal::error::k_ok)
    {
        return tx_init_rc;
    }

    const std::uintptr_t dr_addr = base + k_dr;
    const auto dma_count = static_cast<std::uint16_t>(length);

    const std::int32_t rx_start = m_dma->start_transfer(inst.dma_ctrl, inst.rx_stream, dr_addr,
                                                        reinterpret_cast<std::uintptr_t>(rx_target),
                                                        dma_count, &stm32_spi::on_dma_rx, &scratch);
    if (rx_start != hal::error::k_ok)
    {
        return rx_start;
    }

    const std::int32_t tx_start = m_dma->start_transfer(inst.dma_ctrl, inst.tx_stream, dr_addr,
                                                        reinterpret_cast<std::uintptr_t>(tx_source),
                                                        dma_count, &stm32_spi::on_dma_tx, &scratch);
    if (tx_start != hal::error::k_ok)
    {
        const std::int32_t stop_rx = m_dma->stop_stream(inst.dma_ctrl, inst.rx_stream);
        if (stop_rx != hal::error::k_ok)
        {
            return stop_rx;
        }
        return tx_start;
    }

    m_env->bus->set_bits32(base, k_cr2, k_cr2_rxdmaen | k_cr2_txdmaen);

    std::int32_t result = hal::error::k_timed_out;
    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        const bool rx_busy = m_dma->is_busy(inst.dma_ctrl, inst.rx_stream);
        const bool tx_busy = m_dma->is_busy(inst.dma_ctrl, inst.tx_stream);
        const std::uint32_t sr = m_env->bus->read32(base, k_sr);
        if (m_env->bus->had_bus_fault())
        {
            result = hal::error::k_io;
            break;
        }
        if (((scratch.rx_flags | scratch.tx_flags) & hal::k_dma_flag_error) != 0U)
        {
            result = hal::error::k_io;
            break;
        }
        // RM0090 / ES0182 §2.12.1 closing sequence: both DMA streams finished, TXE=1, BSY=0.
        if (!rx_busy && !tx_busy && (sr & k_sr_txe) != 0U && (sr & k_sr_bsy) == 0U)
        {
            result = hal::error::k_ok;
            break;
        }
    }

    m_env->bus->clear_bits32(base, k_cr2, k_cr2_rxdmaen | k_cr2_txdmaen);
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
    if (result == hal::error::k_ok && rx_data != nullptr)
    {
        m_env->cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(rx_data), length);
    }
    return result;
}

std::int32_t stm32_spi::slave_rx_interrupt_enable(hal::spi_id id,
                                                  hal::spi_slave_rx_callback_fn callback,
                                                  void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }

    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;

    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_slave[idx].callback = callback;
    m_slave[idx].arg = arg;
    m_slave[idx].active = true;

    m_env->irqs->enable_line(m_desc->instances[idx].irqn, k_spi_nvic_priority);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_spe);
    m_env->bus->set_bits32(base, k_cr2, k_cr2_rxneie);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_spi::slave_rx_interrupt_disable(hal::spi_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }

    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;

    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bits32(base, k_cr2, k_cr2_rxneie);
    m_slave[idx].callback = nullptr;
    m_slave[idx].arg = nullptr;
    m_slave[idx].active = false;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_spi::slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::size_t>(id);
    write_dr(idx, m_desc->instances[idx].base, value);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool stm32_spi::is_async_active(hal::spi_id id) const noexcept
{
    return valid_id(id) && m_async[static_cast<std::size_t>(id)].active;
}

std::uint32_t stm32_spi::overrun_count(hal::spi_id id) const noexcept
{
    return valid_id(id) ? m_overruns[static_cast<std::size_t>(id)] : 0U;
}

void stm32_spi::handle_irq(std::uint8_t idx) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_id(static_cast<hal::spi_id>(idx)))
    {
        return;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    const std::uint32_t sr = m_env->bus->read32(base, k_sr);
    if ((sr & k_sr_ovr) != 0U)
    {
        ++m_overruns[idx];
        // Clear OVR only if neither RXNE nor async/slave handler is about to consume DR.
        if ((sr & k_sr_rxne) == 0U)
        {
            // RM0385 §32.5.10: OVR clears on a DR read then an SR read. A 32-bit DR read on F7
            // would pop up to four 8-bit frames, so F7 uses the frame-width read.
            if (is_v2())
            {
                m_last_dropped[idx] = read_dr(idx, base);
            }
            else
            {
                m_env->bus->read_discard32(base, k_dr);
            }
            m_env->bus->read_discard32(base, k_sr);
        }
    }

    async_state& st = m_async[idx];
    if (st.active)
    {
        if ((sr & k_sr_rxne) != 0U && st.rx_index < st.length)
        {
            const std::uint8_t in_b = read_dr(idx, base);
            if (st.rx_buf != nullptr)
            {
                st.rx_buf[st.rx_index] = in_b;
            }
            ++st.rx_index;
            if (st.rx_index >= st.length)
            {
                m_env->bus->clear_bits32(base, k_cr2, k_cr2_txeie | k_cr2_rxneie | k_cr2_errie);
                st.active = false;
                if (st.callback != nullptr)
                {
                    st.callback(st.arg);
                }
            }
        }

        if (st.active && (sr & k_sr_txe) != 0U && st.tx_index < st.length)
        {
            const std::uint8_t out_b = (st.tx_buf != nullptr) ? st.tx_buf[st.tx_index] : 0xFFU;
            write_dr(idx, base, out_b);
            ++st.tx_index;
            if (st.tx_index >= st.length)
            {
                m_env->bus->clear_bits32(base, k_cr2, k_cr2_txeie);
            }
        }
        return;
    }

    const slave_state& slave = m_slave[idx];
    if (slave.active && (sr & k_sr_rxne) != 0U)
    {
        const std::uint8_t rx_byte = read_dr(idx, base);
        if (slave.callback != nullptr)
        {
            slave.callback(slave.arg, rx_byte);
        }
    }
}

} // namespace hephaestus::drivers
