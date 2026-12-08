// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/spi_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── Cadence SPI register map (UG585 §17.4 / App. B.30) ────────
constexpr std::uint32_t k_config = 0x00U;
constexpr std::uint32_t k_intr_status = 0x04U;
constexpr std::uint32_t k_intr_en = 0x08U;
constexpr std::uint32_t k_intr_dis = 0x0CU;
constexpr std::uint32_t k_en = 0x14U;
constexpr std::uint32_t k_delay = 0x18U;
constexpr std::uint32_t k_tx_data = 0x1CU;
constexpr std::uint32_t k_rx_data = 0x20U;
constexpr std::uint32_t k_tx_thres = 0x28U;
constexpr std::uint32_t k_rx_thres = 0x2CU;

constexpr std::uint32_t k_cfg_mode_sel = 1U << 0U;
constexpr std::uint32_t k_cfg_cpol = 1U << 1U;
constexpr std::uint32_t k_cfg_cpha = 1U << 2U;
constexpr std::uint32_t k_cfg_baud_shift = 3U;
constexpr std::uint32_t k_cfg_cs_shift = 10U;
// UG585 §17.4.2: CS[13:10] are active-low. 0xE drives nSS0 and leaves nSS1 high.
constexpr std::uint32_t k_cfg_cs_ss0 = 0xEU << k_cfg_cs_shift;
constexpr std::uint32_t k_cfg_manual_cs = 1U << 14U;
constexpr std::uint32_t k_cfg_man_start_en = 1U << 15U;
constexpr std::uint32_t k_cfg_man_start = 1U << 16U;

constexpr std::uint32_t k_isr_rx_ovr = 1U << 0U;
constexpr std::uint32_t k_isr_tx_nf = 1U << 2U;
constexpr std::uint32_t k_isr_rx_ne = 1U << 4U;
constexpr std::uint32_t k_isr_tx_uf = 1U << 6U;
constexpr std::uint32_t k_all_irq_bits = 0x7FU;
constexpr std::uint8_t k_spi_gic_priority = 0xA0U;

} // namespace

const cadence_spi_descriptor k_zynq7000_spi_desc{{{
    {0xE0006000U, 58U},
    {0xE0007000U, 81U},
}}};

cadence_spi::cadence_spi(const cadence_spi_descriptor& desc, core::environment& env,
                         cadence_spi_board_hooks* hooks, core::ownership_registry* ownership,
                         std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_hooks(hooks)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t cadence_spi::instance_of(hal::spi_id id) noexcept
{
    switch (id)
    {
        case hal::spi_id::spi1: return 0;
        case hal::spi_id::spi2: return 1;
        default: return -1;
    }
}

std::int32_t cadence_spi::init(const hal::spi_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(config.id);
    if (inst_s < 0)
    {
        return hal::error::k_invalid;
    }
    if (config.bit_order == hal::spi_bit_order::lsb_first ||
        config.data_size != hal::spi_data_size::bits8)
    {
        return hal::error::k_no_sys;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(inst, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(inst, m_owner_id, m_env->domain);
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
            const std::int32_t rel = m_ownership->release(inst, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    if (m_hooks != nullptr)
    {
        m_hooks->prepare_clock_and_reset(inst);
    }

    const std::uintptr_t base = m_desc->instances[inst].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_en, 0U);

    // UG585 App. B.30: BAUD_RATE_DIV=000 is reserved; clamp div2(0) to div4(1).
    std::uint32_t baud_field = static_cast<std::uint32_t>(config.prescaler) & 0x7U;
    if (baud_field == 0U)
    {
        baud_field = 1U;
    }

    std::uint32_t cfg = 0U;
    if (config.master)
    {
        cfg = k_cfg_mode_sel | k_cfg_manual_cs | k_cfg_man_start_en | (0xFU << k_cfg_cs_shift);
    }
    if (config.mode == hal::spi_mode::mode1 || config.mode == hal::spi_mode::mode3)
    {
        cfg |= k_cfg_cpha;
    }
    if (config.mode == hal::spi_mode::mode2 || config.mode == hal::spi_mode::mode3)
    {
        cfg |= k_cfg_cpol;
    }
    cfg |= (baud_field << k_cfg_baud_shift);

    m_env->bus->write32(base, k_config, cfg);
    m_env->bus->write32(base, k_tx_thres, 1U);
    m_env->bus->write32(base, k_rx_thres, 1U);
    m_env->bus->write32(base, k_delay, 0U);
    const std::uint32_t stale_isr = m_env->bus->read32(base, k_intr_status);
    m_env->bus->write32(base, k_intr_status, stale_isr);
    if (config.master)
    {
        m_env->bus->write32(base, k_en, 1U);
    }

    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(inst, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_io;
    }

    m_fifo_errors[inst] = 0U;
    m_ready[inst] = true;
    return hal::error::k_ok;
}

std::int32_t cadence_spi::deinit(hal::spi_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto inst = static_cast<std::uint8_t>(inst_s);
    if (m_ownership != nullptr && m_ownership->verify_owner(inst, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    const std::uintptr_t base = m_desc->instances[inst].base;
    m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
    m_env->bus->write32(base, k_en, 0U);
    m_env->irqs->disable_line(m_desc->instances[inst].gic_id);
    m_async[inst] = async_state{};
    m_slave[inst] = slave_state{};
    m_ready[inst] = false;
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(inst, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_spi::transfer(hal::spi_id id, const std::uint8_t* tx_data,
                                   std::uint8_t* rx_data, std::size_t length,
                                   std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0 || !m_ready[static_cast<std::size_t>(inst_s)])
    {
        return hal::error::k_invalid;
    }
    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;

    if (m_hooks != nullptr)
    {
        m_hooks->select_cs_before_transfer(inst);
    }

    m_env->bus->clear_bus_fault();
    std::uint32_t cfg = m_env->bus->read32(base, k_config);
    cfg = (cfg & ~(0xFU << k_cfg_cs_shift)) | k_cfg_cs_ss0;
    m_env->bus->write32(base, k_config, cfg);
    m_env->bus->write32(base, k_en, 0U);
    m_env->bus->write32(base, k_en, 1U);

    std::int32_t rc = hal::error::k_ok;
    for (std::size_t i = 0U; i < length; ++i)
    {
        rc = core::wait_register_bits(*m_env->bus, base, k_intr_status, k_isr_tx_nf, k_isr_tx_nf,
                                      *m_env->clock, timeout_us, max_polls);
        if (rc != hal::error::k_ok)
        {
            break;
        }
        const std::uint8_t tx = (tx_data != nullptr) ? tx_data[i] : 0xFFU;
        m_env->bus->write32(base, k_tx_data, tx);
        m_env->bus->set_bits32(base, k_config, k_cfg_man_start);

        rc = core::wait_register_bits(*m_env->bus, base, k_intr_status, k_isr_rx_ne, k_isr_rx_ne,
                                      *m_env->clock, timeout_us, max_polls);
        if (rc != hal::error::k_ok)
        {
            break;
        }
        const auto rx = static_cast<std::uint8_t>(m_env->bus->read32(base, k_rx_data) & 0xFFU);
        if (rx_data != nullptr)
        {
            rx_data[i] = rx;
        }
    }

    cfg = m_env->bus->read32(base, k_config);
    cfg |= (0xFU << k_cfg_cs_shift);
    m_env->bus->write32(base, k_config, cfg);
    if (m_hooks != nullptr)
    {
        m_hooks->release_cs_after_transfer(inst);
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : rc;
}

std::uint8_t cadence_spi::transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept
{
    std::uint8_t rx = 0U;
    if (transfer(id, &tx_byte, &rx, 1U) != hal::error::k_ok)
    {
        return 0U;
    }
    return rx;
}

std::int32_t cadence_spi::transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                         std::uint8_t* rx_data, std::size_t length,
                                         hal::spi_callback_fn callback, void* arg) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0 || !m_ready[static_cast<std::size_t>(inst_s)])
    {
        if (callback != nullptr)
        {
            callback(arg);
        }
        return hal::error::k_invalid;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;

    const core::irq_lock_guard lock(*m_env->irq_guard);
    if (m_async[inst].active)
    {
        return hal::error::k_busy;
    }

    async_state& a = m_async[inst];
    a.tx = tx_data;
    a.rx = rx_data;
    a.len = length;
    a.idx = 0U;
    a.cb = callback;
    a.arg = arg;
    a.active = true;

    if (m_hooks != nullptr)
    {
        m_hooks->select_cs_before_transfer(inst);
    }

    std::uint32_t cfg = m_env->bus->read32(base, k_config);
    cfg |= k_cfg_man_start_en;
    cfg = (cfg & ~(0xFU << k_cfg_cs_shift)) | k_cfg_cs_ss0;
    m_env->bus->write32(base, k_config, cfg);
    m_env->bus->write32(base, k_en, 0U);
    m_env->bus->write32(base, k_en, 1U);
    m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
    m_env->bus->write32(base, k_intr_en, k_isr_rx_ne);

    // Kick byte 0 before any refill (UG585 §17.2.1).
    const std::uint8_t first = (a.tx != nullptr) ? a.tx[0U] : 0xFFU;
    m_env->bus->write32(base, k_tx_data, first);
    m_env->bus->set_bits32(base, k_config, k_cfg_man_start);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_spi::transfer_dma(hal::spi_id /* id */, const std::uint8_t* /* tx_data */,
                                       std::uint8_t* /* rx_data */, std::size_t /* length */,
                                       std::uint32_t /* timeout_loops */) noexcept
{
    return hal::error::k_no_sys;
}

std::int32_t cadence_spi::slave_rx_interrupt_enable(hal::spi_id id,
                                                    hal::spi_slave_rx_callback_fn callback,
                                                    void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0 || !m_ready[static_cast<std::size_t>(inst_s)])
    {
        return hal::error::k_invalid;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;

    const core::irq_lock_guard lock(*m_env->irq_guard);
    slave_state& sl = m_slave[inst];
    sl.rx_cb = callback;
    sl.arg = arg;
    sl.active = true;

    m_env->bus->clear_bits32(base, k_config, k_cfg_mode_sel | k_cfg_manual_cs | k_cfg_man_start_en);
    m_env->bus->write32(base, k_tx_data, sl.tx_byte);
    m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
    m_env->bus->write32(base, k_intr_en, k_isr_rx_ne);
    m_env->bus->write32(base, k_en, 1U);
    m_env->irqs->enable_line(m_desc->instances[inst].gic_id, k_spi_gic_priority);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_spi::slave_rx_interrupt_disable(hal::spi_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0)
    {
        return hal::error::k_invalid;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
    m_env->irqs->disable_line(m_desc->instances[inst].gic_id);
    m_slave[inst].active = false;
    m_slave[inst].rx_cb = nullptr;
    m_slave[inst].arg = nullptr;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_spi::slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t inst_s = instance_of(id);
    if (inst_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto inst = static_cast<std::uint8_t>(inst_s);
    m_slave[inst].tx_byte = value;
    if (m_ready[inst])
    {
        m_env->bus->write32(m_desc->instances[inst].base, k_tx_data, value);
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool cadence_spi::is_async_active(hal::spi_id id) const noexcept
{
    const std::int32_t inst = instance_of(id);
    return inst >= 0 && m_async[static_cast<std::size_t>(inst)].active;
}

std::uint32_t cadence_spi::fifo_error_count(hal::spi_id id) const noexcept
{
    const std::int32_t inst = instance_of(id);
    return inst >= 0 ? m_fifo_errors[static_cast<std::size_t>(inst)] : 0U;
}

bool cadence_spi::handle_irq_by_gic_id(std::uint32_t gic_id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return false;
    }

    std::int32_t inst_s = -1;
    for (std::uint8_t i = 0U; i < 2U; ++i)
    {
        if (m_desc->instances[i].gic_id == gic_id)
        {
            inst_s = i;
            break;
        }
    }
    if (inst_s < 0)
    {
        return false;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;
    const std::uint32_t isr = m_env->bus->read32(base, k_intr_status);
    if ((isr & (k_isr_rx_ovr | k_isr_tx_uf)) != 0U)
    {
        ++m_fifo_errors[inst];
    }

    const slave_state& slave = m_slave[inst];
    if (slave.active && (isr & k_isr_rx_ne) != 0U)
    {
        for (std::uint32_t i = 0U; i < 128U; ++i)
        {
            if ((m_env->bus->read32(base, k_intr_status) & k_isr_rx_ne) == 0U)
            {
                break;
            }
            const auto rx = static_cast<std::uint8_t>(m_env->bus->read32(base, k_rx_data) & 0xFFU);
            if (slave.rx_cb != nullptr)
            {
                slave.rx_cb(slave.arg, rx);
            }
        }
        m_env->bus->write32(base, k_intr_status, isr);
        m_env->bus->write32(base, k_tx_data, slave.tx_byte);
        return true;
    }

    async_state& a = m_async[inst];
    if (!a.active)
    {
        m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
        if (isr != 0U)
        {
            m_env->bus->write32(base, k_intr_status, isr);
        }
        for (std::uint32_t i = 0U; i < 128U; ++i)
        {
            if ((m_env->bus->read32(base, k_intr_status) & k_isr_rx_ne) == 0U)
            {
                break;
            }
            m_env->bus->read_discard32(base, k_rx_data);
        }
        return false;
    }

    for (std::uint32_t i = 0U; i < 128U && a.idx < a.len; ++i)
    {
        if ((m_env->bus->read32(base, k_intr_status) & k_isr_rx_ne) == 0U)
        {
            break;
        }
        const auto rx = static_cast<std::uint8_t>(m_env->bus->read32(base, k_rx_data) & 0xFFU);
        if (a.rx != nullptr)
        {
            a.rx[a.idx] = rx;
        }
        ++a.idx;
        if (a.idx < a.len && (m_env->bus->read32(base, k_intr_status) & k_isr_tx_nf) != 0U)
        {
            const std::uint8_t b = (a.tx != nullptr) ? a.tx[a.idx] : 0xFFU;
            m_env->bus->write32(base, k_tx_data, b);
            m_env->bus->set_bits32(base, k_config, k_cfg_man_start);
        }
    }

    if (isr != 0U)
    {
        m_env->bus->write32(base, k_intr_status, isr);
    }

    if (a.idx >= a.len)
    {
        a.active = false;
        m_env->bus->write32(base, k_intr_dis, k_all_irq_bits);
        for (std::uint32_t i = 0U; i < 128U; ++i)
        {
            if ((m_env->bus->read32(base, k_intr_status) & k_isr_rx_ne) == 0U)
            {
                break;
            }
            m_env->bus->read_discard32(base, k_rx_data);
        }
        std::uint32_t cfg = m_env->bus->read32(base, k_config);
        cfg |= (0xFU << k_cfg_cs_shift) | k_cfg_man_start_en;
        m_env->bus->write32(base, k_config, cfg);
        if (m_hooks != nullptr)
        {
            m_hooks->release_cs_after_transfer(inst);
        }
        m_env->irqs->disable_line(gic_id);
        if (a.cb != nullptr)
        {
            a.cb(a.arg);
        }
    }
    return true;
}

} // namespace hephaestus::drivers
