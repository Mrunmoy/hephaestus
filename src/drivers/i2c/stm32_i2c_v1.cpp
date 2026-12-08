// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/i2c_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── STM32 I2C v1 registers (RM0033 §23 / RM0090 §27) ─────────
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_cr2 = 0x04U;
constexpr std::uint32_t k_oar1 = 0x08U;
constexpr std::uint32_t k_dr = 0x10U;
constexpr std::uint32_t k_sr1 = 0x14U;
constexpr std::uint32_t k_sr2 = 0x18U;
constexpr std::uint32_t k_ccr = 0x1CU;
constexpr std::uint32_t k_trise = 0x20U;

constexpr std::uint32_t k_cr1_pe = 1U << 0U;
constexpr std::uint32_t k_cr1_start = 1U << 8U;
constexpr std::uint32_t k_cr1_stop = 1U << 9U;
constexpr std::uint32_t k_cr1_ack = 1U << 10U;
constexpr std::uint32_t k_cr1_swrst = 1U << 15U;

constexpr std::uint32_t k_cr2_iterren = 1U << 8U;
constexpr std::uint32_t k_cr2_itevten = 1U << 9U;
constexpr std::uint32_t k_cr2_itbufen = 1U << 10U;

constexpr std::uint32_t k_sr1_sb = 1U << 0U;
constexpr std::uint32_t k_sr1_addr = 1U << 1U;
constexpr std::uint32_t k_sr1_btf = 1U << 2U;
constexpr std::uint32_t k_sr1_stopf = 1U << 4U;
constexpr std::uint32_t k_sr1_rxne = 1U << 6U;
constexpr std::uint32_t k_sr1_txe = 1U << 7U;
constexpr std::uint32_t k_sr1_berr = 1U << 8U;
constexpr std::uint32_t k_sr1_arlo = 1U << 9U;
constexpr std::uint32_t k_sr1_af = 1U << 10U;

constexpr std::uint32_t k_sr2_busy = 1U << 1U;
constexpr std::uint32_t k_sr2_tra = 1U << 2U;
constexpr std::uint32_t k_ccr_fs = 1U << 15U;

constexpr std::uint8_t k_i2c_nvic_priority = 0x80U;

constexpr std::array<stm32_i2c_instance_desc, 3U> k_stm32_i2c_instances{{
    {0x40005400U, 31U, 32U},
    {0x40005800U, 33U, 34U},
    {0x40005C00U, 72U, 73U},
}};

} // namespace

const stm32_i2c_descriptor k_stm32f207_i2c_desc{k_stm32_i2c_instances, 2U, 42U, false};
const stm32_i2c_descriptor k_stm32f407_i2c_desc{k_stm32_i2c_instances, 2U, 42U, false};

stm32_i2c_v1::stm32_i2c_v1(const stm32_i2c_descriptor& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_i2c_v1::valid_id(hal::i2c_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < 3U;
}

hal::i2c_error stm32_i2c_v1::check_errors(std::uintptr_t base) noexcept
{
    const std::uint32_t sr1 = m_env->bus->read32(base, k_sr1);
    if ((sr1 & k_sr1_af) != 0U)
    {
        m_env->bus->write32(base, k_sr1, ~k_sr1_af);
        m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
        return hal::i2c_error::nack;
    }
    if ((sr1 & k_sr1_berr) != 0U)
    {
        m_env->bus->write32(base, k_sr1, ~k_sr1_berr);
        m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
        return hal::i2c_error::bus_error;
    }
    if ((sr1 & k_sr1_arlo) != 0U)
    {
        m_env->bus->write32(base, k_sr1, ~k_sr1_arlo);
        return hal::i2c_error::arbitration_lost;
    }
    return hal::i2c_error::ok;
}

bool stm32_i2c_v1::wait_flag(std::uintptr_t base, std::uint32_t reg_off, std::uint32_t bit,
                             std::uint32_t max_polls) noexcept
{
    for (std::uint32_t i = 0U; i < max_polls; ++i)
    {
        if ((m_env->bus->read32(base, reg_off) & bit) != 0U)
        {
            return true;
        }
        if (m_env->bus->had_bus_fault())
        {
            return false;
        }
    }
    return false;
}

void stm32_i2c_v1::apply_timing_registers(std::uintptr_t base, hal::i2c_speed speed,
                                          std::uint32_t apb1_clk_hz) noexcept
{
    const std::uint32_t apb1_mhz = apb1_clk_hz / 1000000U;
    m_env->bus->set_bits32(base, k_cr1, k_cr1_swrst);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_swrst);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_pe);
    m_env->bus->write32(base, k_cr2, apb1_mhz & 0x3FU);

    if (speed == hal::i2c_speed::fast)
    {
        std::uint32_t ccr = apb1_clk_hz / (3U * 400000U);
        if (ccr < 1U)
        {
            ccr = 1U;
        }
        m_env->bus->write32(base, k_ccr, ccr | k_ccr_fs);
        m_env->bus->write32(base, k_trise, (apb1_mhz * 300U / 1000U) + 1U);
    }
    else
    {
        std::uint32_t ccr = apb1_clk_hz / (2U * 100000U);
        if (ccr < 4U)
        {
            ccr = 4U;
        }
        m_env->bus->write32(base, k_ccr, ccr);
        m_env->bus->write32(base, k_trise, apb1_mhz + 1U);
    }

    m_env->bus->write32(base, k_cr1, k_cr1_pe | k_cr1_ack);
}

void stm32_i2c_v1::recover_bus(std::uint8_t idx) noexcept
{
    const std::uintptr_t base = m_desc->instances[idx].base;
    if ((m_env->bus->read32(base, k_sr2) & k_sr2_busy) == 0U)
    {
        return;
    }

    m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((m_env->bus->read32(base, k_sr2) & k_sr2_busy) == 0U)
        {
            break;
        }
    }

    const bus_config_cache& cfg = m_configs[idx];
    if (cfg.configured)
    {
        apply_timing_registers(base, cfg.speed, cfg.apb1_hz);
        if (m_slave[idx].active)
        {
            m_env->bus->write32(base, k_oar1,
                                (static_cast<std::uint32_t>(m_slave[idx].own_addr) << 1U) |
                                    (1U << 14U));
        }
    }
    ++m_recoveries[idx];
}

std::int32_t stm32_i2c_v1::init(const hal::i2c_config& config, std::uint32_t apb1_clk_hz) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }

    // RM0033 / RM0090 I2C v1 lacks I2C_FLTR; never silently ignore unsupported filter config.
    if (!m_desc->has_fltr_reg && (!config.analog_filter || config.digital_filter_coeff > 0U))
    {
        return hal::error::k_no_sys;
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

    const std::uint32_t clk_token = clock_token_i2c(config.id);
    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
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

    const std::uint32_t pclk =
        (apb1_clk_hz > 0U) ? apb1_clk_hz : m_env->clocks->peripheral_clock_hz(clk_token);
    const std::uint32_t apb1_mhz = pclk / 1000000U;
    if (apb1_mhz < m_desc->min_apb1_mhz || apb1_mhz > m_desc->max_apb1_mhz)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(idx, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    apply_timing_registers(m_desc->instances[idx].base, config.speed, pclk);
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

    m_configs[idx].speed = config.speed;
    m_configs[idx].apb1_hz = pclk;
    m_configs[idx].configured = true;
    m_recoveries[idx] = 0U;
    return hal::error::k_ok;
}

std::int32_t stm32_i2c_v1::deinit(hal::i2c_id id) noexcept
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
    m_env->bus->clear_bits32(base, k_cr2, k_cr2_iterren | k_cr2_itevten | k_cr2_itbufen);
    m_env->bus->clear_bits32(base, k_cr1, k_cr1_pe);
    m_env->irqs->disable_line(m_desc->instances[idx].ev_irqn);
    m_env->irqs->disable_line(m_desc->instances[idx].er_irqn);
    m_async[idx] = async_state{};
    m_slave[idx] = slave_state{};
    m_configs[idx] = bus_config_cache{};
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

hal::i2c_error stm32_i2c_v1::write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                   std::size_t length, std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        addr > 0x7FU || (length > 0U && data == nullptr))
    {
        return hal::i2c_error::invalid;
    }

    const auto idx = static_cast<std::uint8_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(base, k_cr1, k_cr1_start);

    if (!wait_flag(base, k_sr1, k_sr1_sb, max_polls))
    {
        recover_bus(idx);
        return m_env->bus->had_bus_fault() ? hal::i2c_error::bus_error : hal::i2c_error::timeout;
    }

    m_env->bus->write32(base, k_dr, static_cast<std::uint32_t>(addr) << 1U);

    if (!wait_flag(base, k_sr1, k_sr1_addr, max_polls))
    {
        const hal::i2c_error err = check_errors(base);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    m_env->bus->read_discard32(base, k_sr1);
    m_env->bus->read_discard32(base, k_sr2);

    for (std::size_t i = 0U; i < length; ++i)
    {
        if (!wait_flag(base, k_sr1, k_sr1_txe, max_polls))
        {
            const hal::i2c_error err = check_errors(base);
            if (err != hal::i2c_error::ok)
            {
                return err;
            }
            recover_bus(idx);
            return hal::i2c_error::timeout;
        }
        m_env->bus->write32(base, k_dr, data[i]);
    }

    if (!wait_flag(base, k_sr1, k_sr1_btf, max_polls))
    {
        const hal::i2c_error err = check_errors(base);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
    return m_env->bus->had_bus_fault() ? hal::i2c_error::bus_error : hal::i2c_error::ok;
}

hal::i2c_error stm32_i2c_v1::read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                  std::size_t length, std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        addr > 0x7FU || (length > 0U && data == nullptr))
    {
        return hal::i2c_error::invalid;
    }
    if (length == 0U)
    {
        return hal::i2c_error::ok;
    }

    const auto idx = static_cast<std::uint8_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(base, k_cr1, k_cr1_ack);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_start);

    if (!wait_flag(base, k_sr1, k_sr1_sb, max_polls))
    {
        recover_bus(idx);
        return m_env->bus->had_bus_fault() ? hal::i2c_error::bus_error : hal::i2c_error::timeout;
    }

    m_env->bus->write32(base, k_dr, (static_cast<std::uint32_t>(addr) << 1U) | 1U);

    if (!wait_flag(base, k_sr1, k_sr1_addr, max_polls))
    {
        const hal::i2c_error err = check_errors(base);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    if (length == 1U)
    {
        m_env->bus->clear_bits32(base, k_cr1, k_cr1_ack);
        m_env->bus->read_discard32(base, k_sr1);
        m_env->bus->read_discard32(base, k_sr2);
        m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);

        if (!wait_flag(base, k_sr1, k_sr1_rxne, max_polls))
        {
            recover_bus(idx);
            return hal::i2c_error::timeout;
        }
        data[0U] = static_cast<std::uint8_t>(m_env->bus->read32(base, k_dr) & 0xFFU);
    }
    else
    {
        m_env->bus->read_discard32(base, k_sr1);
        m_env->bus->read_discard32(base, k_sr2);

        for (std::size_t i = 0U; i < length; ++i)
        {
            if (i == length - 1U)
            {
                m_env->bus->clear_bits32(base, k_cr1, k_cr1_ack);
                m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
            }
            if (!wait_flag(base, k_sr1, k_sr1_rxne, max_polls))
            {
                const hal::i2c_error err = check_errors(base);
                if (err != hal::i2c_error::ok)
                {
                    return err;
                }
                recover_bus(idx);
                return hal::i2c_error::timeout;
            }
            data[i] = static_cast<std::uint8_t>(m_env->bus->read32(base, k_dr) & 0xFFU);
        }
    }

    return m_env->bus->had_bus_fault() ? hal::i2c_error::bus_error : hal::i2c_error::ok;
}

hal::i2c_error stm32_i2c_v1::write_read(hal::i2c_id id, std::uint8_t addr,
                                        const std::uint8_t* tx_data, std::size_t tx_length,
                                        std::uint8_t* rx_data, std::size_t rx_length,
                                        std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        addr > 0x7FU || (tx_length > 0U && tx_data == nullptr) ||
        (rx_length > 0U && rx_data == nullptr))
    {
        return hal::i2c_error::invalid;
    }

    const auto idx = static_cast<std::uint8_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(base, k_cr1, k_cr1_start);

    if (!wait_flag(base, k_sr1, k_sr1_sb, max_polls))
    {
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    m_env->bus->write32(base, k_dr, static_cast<std::uint32_t>(addr) << 1U);
    if (!wait_flag(base, k_sr1, k_sr1_addr, max_polls))
    {
        const hal::i2c_error err = check_errors(base);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    m_env->bus->read_discard32(base, k_sr1);
    m_env->bus->read_discard32(base, k_sr2);

    for (std::size_t i = 0U; i < tx_length; ++i)
    {
        if (!wait_flag(base, k_sr1, k_sr1_txe, max_polls))
        {
            const hal::i2c_error err = check_errors(base);
            if (err != hal::i2c_error::ok)
            {
                return err;
            }
            recover_bus(idx);
            return hal::i2c_error::timeout;
        }
        m_env->bus->write32(base, k_dr, tx_data[i]);
    }

    if (!wait_flag(base, k_sr1, k_sr1_btf, max_polls))
    {
        const hal::i2c_error err = check_errors(base);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
        recover_bus(idx);
        return hal::i2c_error::timeout;
    }

    return read(id, addr, rx_data, rx_length, max_polls);
}

std::int32_t stm32_i2c_v1::write_async(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                       std::size_t length, hal::i2c_callback_fn callback,
                                       void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        addr > 0x7FU || length == 0U || data == nullptr)
    {
        if (callback != nullptr && length != 0U)
        {
            callback(arg, hal::i2c_error::invalid);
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
    st.tx_buf = data;
    st.rx_buf = nullptr;
    st.length = length;
    st.index = 0U;
    st.addr = addr;
    st.is_read = false;
    st.active = true;
    st.callback = callback;
    st.arg = arg;

    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    m_env->irqs->enable_line(m_desc->instances[idx].er_irqn, k_i2c_nvic_priority);
    m_env->bus->set_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen | k_cr2_iterren);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_start);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v1::read_async(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                      std::size_t length, hal::i2c_callback_fn callback,
                                      void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        addr > 0x7FU || length == 0U || data == nullptr)
    {
        if (callback != nullptr && length != 0U)
        {
            callback(arg, hal::i2c_error::invalid);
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
    st.tx_buf = nullptr;
    st.rx_buf = data;
    st.length = length;
    st.index = 0U;
    st.addr = addr;
    st.is_read = true;
    st.active = true;
    st.callback = callback;
    st.arg = arg;

    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    m_env->irqs->enable_line(m_desc->instances[idx].er_irqn, k_i2c_nvic_priority);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_ack);
    m_env->bus->set_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen | k_cr2_iterren);
    m_env->bus->set_bits32(base, k_cr1, k_cr1_start);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v1::slave_init(hal::i2c_id id, std::uint8_t own_addr,
                                      hal::i2c_slave_rx_callback_fn rx_callback,
                                      hal::i2c_slave_tx_callback_fn tx_callback, void* arg,
                                      std::uint32_t apb1_clk_hz) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id) ||
        own_addr > 0x7FU)
    {
        return hal::error::k_invalid;
    }

    const auto idx = static_cast<std::size_t>(id);
    const std::uint32_t clk_token = clock_token_i2c(id);
    [[maybe_unused]] const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
    const std::uint32_t pclk =
        (apb1_clk_hz > 0U) ? apb1_clk_hz : m_env->clocks->peripheral_clock_hz(clk_token);
    const std::uint32_t apb1_mhz = pclk / 1000000U;
    if (apb1_mhz < m_desc->min_apb1_mhz || apb1_mhz > m_desc->max_apb1_mhz)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    apply_timing_registers(base, hal::i2c_speed::standard, pclk);
    m_env->bus->write32(base, k_oar1, (static_cast<std::uint32_t>(own_addr) << 1U) | (1U << 14U));
    m_env->bus->write32(base, k_cr1, k_cr1_pe | k_cr1_ack);

    m_configs[idx].speed = hal::i2c_speed::standard;
    m_configs[idx].apb1_hz = pclk;
    m_configs[idx].configured = true;

    slave_state& sl = m_slave[idx];
    sl.rx_callback = rx_callback;
    sl.tx_callback = tx_callback;
    sl.arg = arg;
    sl.own_addr = own_addr;
    sl.rx_index = 0U;
    sl.tx_index = 0U;
    sl.tx_length = 0U;
    sl.is_tx = false;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v1::slave_enable(hal::i2c_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;

    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    m_env->irqs->enable_line(m_desc->instances[idx].er_irqn, k_i2c_nvic_priority);
    m_env->bus->set_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen | k_cr2_iterren);
    m_slave[idx].active = true;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v1::slave_disable(hal::i2c_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(id))
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::size_t>(id);
    const std::uintptr_t base = m_desc->instances[idx].base;

    m_env->bus->clear_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen | k_cr2_iterren);
    m_env->irqs->disable_line(m_desc->instances[idx].ev_irqn);
    m_env->irqs->disable_line(m_desc->instances[idx].er_irqn);
    m_slave[idx].active = false;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::uint32_t stm32_i2c_v1::recovery_count(hal::i2c_id id) const noexcept
{
    return valid_id(id) ? m_recoveries[static_cast<std::size_t>(id)] : 0U;
}

bool stm32_i2c_v1::is_async_active(hal::i2c_id id) const noexcept
{
    return valid_id(id) && m_async[static_cast<std::size_t>(id)].active;
}

void stm32_i2c_v1::handle_slave_event_irq(std::uint8_t idx) noexcept
{
    slave_state& sl = m_slave[idx];
    const std::uintptr_t base = m_desc->instances[idx].base;
    const std::uint32_t sr1 = m_env->bus->read32(base, k_sr1);

    if ((sr1 & k_sr1_addr) != 0U)
    {
        m_env->bus->read_discard32(base, k_sr1);
        const std::uint32_t sr2 = m_env->bus->read32(base, k_sr2);
        if ((sr2 & k_sr2_tra) != 0U)
        {
            sl.is_tx = true;
            sl.tx_length = 0U;
            sl.tx_index = 0U;
            if (sl.tx_callback != nullptr)
            {
                sl.tx_callback(sl.arg, sl.tx_buf.data(), &sl.tx_length, k_slave_buffer_size);
                if (sl.tx_length > k_slave_buffer_size)
                {
                    sl.tx_length = k_slave_buffer_size;
                }
            }
        }
        else
        {
            sl.is_tx = false;
            sl.rx_index = 0U;
        }
        return;
    }

    if (!sl.is_tx && (sr1 & k_sr1_rxne) != 0U)
    {
        const auto byte = static_cast<std::uint8_t>(m_env->bus->read32(base, k_dr) & 0xFFU);
        if (sl.rx_index < k_slave_buffer_size)
        {
            sl.rx_buf[sl.rx_index++] = byte;
        }
        return;
    }

    if (sl.is_tx && (sr1 & k_sr1_txe) != 0U)
    {
        m_env->bus->write32(base, k_dr,
                            (sl.tx_index < sl.tx_length) ? sl.tx_buf[sl.tx_index++] : 0xFFU);
        return;
    }

    if ((sr1 & k_sr1_stopf) != 0U)
    {
        m_env->bus->set_bits32(base, k_cr1, k_cr1_pe);
        if (!sl.is_tx && sl.rx_callback != nullptr)
        {
            sl.rx_callback(sl.arg, sl.rx_buf.data(), sl.rx_index);
        }
        sl.rx_index = 0U;
    }
}

void stm32_i2c_v1::handle_event_irq(std::uint8_t idx) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || idx >= 3U)
    {
        return;
    }

    async_state& st = m_async[idx];
    if (st.active)
    {
        const std::uintptr_t base = m_desc->instances[idx].base;
        const std::uint32_t sr1 = m_env->bus->read32(base, k_sr1);

        if ((sr1 & k_sr1_sb) != 0U)
        {
            const std::uint32_t dr_val =
                (static_cast<std::uint32_t>(st.addr) << 1U) | (st.is_read ? 1U : 0U);
            m_env->bus->write32(base, k_dr, dr_val);
            return;
        }

        if ((sr1 & k_sr1_addr) != 0U)
        {
            m_env->bus->read_discard32(base, k_sr1);
            m_env->bus->read_discard32(base, k_sr2);
            if (st.is_read && st.length == 1U)
            {
                m_env->bus->clear_bits32(base, k_cr1, k_cr1_ack);
                m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
            }
            return;
        }

        if (!st.is_read && (sr1 & k_sr1_txe) != 0U)
        {
            if (st.index < st.length)
            {
                m_env->bus->write32(base, k_dr, st.tx_buf[st.index++]);
            }
            else
            {
                m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
                m_env->bus->clear_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen);
                st.active = false;
                if (st.callback != nullptr)
                {
                    st.callback(st.arg, hal::i2c_error::ok);
                }
            }
            return;
        }

        if (st.is_read && (sr1 & k_sr1_rxne) != 0U)
        {
            st.rx_buf[st.index++] =
                static_cast<std::uint8_t>(m_env->bus->read32(base, k_dr) & 0xFFU);
            if (st.index >= st.length)
            {
                m_env->bus->clear_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen);
                st.active = false;
                if (st.callback != nullptr)
                {
                    st.callback(st.arg, hal::i2c_error::ok);
                }
            }
            else if (st.index == st.length - 1U)
            {
                m_env->bus->clear_bits32(base, k_cr1, k_cr1_ack);
                m_env->bus->set_bits32(base, k_cr1, k_cr1_stop);
            }
        }
        return;
    }

    if (m_slave[idx].active)
    {
        handle_slave_event_irq(idx);
    }
}

void stm32_i2c_v1::handle_error_irq(std::uint8_t idx) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || idx >= 3U)
    {
        return;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    slave_state& sl = m_slave[idx];
    if (sl.active)
    {
        if ((m_env->bus->read32(base, k_sr1) & k_sr1_af) != 0U)
        {
            m_env->bus->write32(base, k_sr1, ~k_sr1_af);
            sl.tx_index = 0U;
            sl.tx_length = 0U;
            return;
        }
    }

    async_state& st = m_async[idx];
    if (!st.active)
    {
        return;
    }

    const hal::i2c_error err = check_errors(base);
    if (err != hal::i2c_error::ok)
    {
        m_env->bus->clear_bits32(base, k_cr2, k_cr2_itevten | k_cr2_itbufen | k_cr2_iterren);
        st.active = false;
        if (st.callback != nullptr)
        {
            st.callback(st.arg, err);
        }
    }
}

} // namespace hephaestus::drivers
