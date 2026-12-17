// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/i2c_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §47.9 register map.
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_cr2 = 0x04U;
constexpr std::uint32_t k_timingr = 0x10U;
constexpr std::uint32_t k_isr = 0x18U;
constexpr std::uint32_t k_icr = 0x1CU;
constexpr std::uint32_t k_rxdr = 0x24U;
constexpr std::uint32_t k_txdr = 0x28U;

constexpr std::uint32_t k_cr1_pe = 1U << 0U;
constexpr std::uint32_t k_cr1_txie = 1U << 1U;
constexpr std::uint32_t k_cr1_rxie = 1U << 2U;
constexpr std::uint32_t k_cr1_addrie = 1U << 3U;
constexpr std::uint32_t k_cr1_nackie = 1U << 4U;
constexpr std::uint32_t k_cr1_stopie = 1U << 5U;
constexpr std::uint32_t k_cr1_tcie = 1U << 6U;
constexpr std::uint32_t k_cr1_errie = 1U << 7U;
constexpr std::uint32_t k_cr1_txdmaen = 1U << 14U;
constexpr std::uint32_t k_cr1_rxdmaen = 1U << 15U;
constexpr std::uint32_t k_cr1_dnf_shift = 8U;
constexpr std::uint32_t k_cr1_anfoff = 1U << 12U;
constexpr std::uint32_t k_cr1_irq =
    k_cr1_txie | k_cr1_rxie | k_cr1_nackie | k_cr1_stopie | k_cr1_tcie | k_cr1_errie;

constexpr std::uint32_t k_cr2_rd_wrn = 1U << 10U;
constexpr std::uint32_t k_cr2_start = 1U << 13U;
constexpr std::uint32_t k_cr2_stop = 1U << 14U;
constexpr std::uint32_t k_cr2_nbytes_shift = 16U;
constexpr std::uint32_t k_cr2_reload = 1U << 24U;
constexpr std::uint32_t k_cr2_autoend = 1U << 25U;
constexpr std::uint32_t k_cr2_nack = 1U << 15U;

constexpr std::uint32_t k_oar1 = 0x08U;
constexpr std::uint32_t k_oar1_oa1en = 1U << 15U;

constexpr std::uint32_t k_isr_addr = 1U << 3U;
constexpr std::uint32_t k_isr_dir = 1U << 16U;
constexpr std::uint32_t k_icr_addrcf = 1U << 3U;
constexpr std::uint8_t k_i2c_nvic_priority = 0x80U;

constexpr std::uint32_t k_isr_txis = 1U << 1U;
constexpr std::uint32_t k_isr_rxne = 1U << 2U;
constexpr std::uint32_t k_isr_nackf = 1U << 4U;
constexpr std::uint32_t k_isr_stopf = 1U << 5U;
constexpr std::uint32_t k_isr_tc = 1U << 6U;
constexpr std::uint32_t k_isr_tcr = 1U << 7U;
constexpr std::uint32_t k_isr_berr = 1U << 8U;
constexpr std::uint32_t k_isr_arlo = 1U << 9U;
constexpr std::uint32_t k_isr_ovr = 1U << 10U;
constexpr std::uint32_t k_isr_faults = k_isr_nackf | k_isr_berr | k_isr_arlo | k_isr_ovr;

constexpr std::uint32_t k_icr_nackcf = 1U << 4U;
constexpr std::uint32_t k_icr_stopcf = 1U << 5U;
constexpr std::uint32_t k_icr_berrcf = 1U << 8U;
constexpr std::uint32_t k_icr_arlocf = 1U << 9U;
constexpr std::uint32_t k_icr_ovrcf = 1U << 10U;

[[nodiscard]] bool solve_timing(std::uint32_t kernel_hz, std::uint32_t target_hz,
                                std::uint32_t& timingr, std::uint32_t& actual_hz) noexcept
{
    // RM0433 §47.4.10: tSCLL = (SCLL+1)*(PRESC+1)*tI2CCLK, same for SCLH.
    if (kernel_hz == 0U || target_hz == 0U || kernel_hz < (target_hz * 4U))
    {
        return false;
    }
    const std::uint32_t half_cycles = kernel_hz / (target_hz * 2U);
    std::uint32_t presc = 0U;
    std::uint32_t scl = half_cycles;
    while (scl > 256U && presc < 15U)
    {
        ++presc;
        scl = half_cycles / (presc + 1U);
    }
    if (scl < 4U || scl > 256U)
    {
        return false;
    }
    const std::uint32_t scll = scl - 1U;
    const std::uint32_t sclh = scl - 1U;
    const std::uint32_t sdadel = (scl > 4U) ? 2U : 0U;
    const std::uint32_t scldel = (scl > 8U) ? 4U : 1U;
    timingr = (presc << 28U) | (scldel << 20U) | (sdadel << 16U) | (sclh << 8U) | scll;
    // Full period is SCLL + SCLH. half_cycles already counts one of those halves.
    const std::uint32_t period_ticks = (presc + 1U) * (scll + 1U + sclh + 1U);
    actual_hz = (period_ticks == 0U) ? 0U : (kernel_hz / period_ticks);
    return actual_hz != 0U && actual_hz <= target_hz;
}

} // namespace

// RM0385 §2.2.2 and Table 40: the F7 I2C is the same IP as H7. I2C1..I2C4 sit on APB1, event
// IRQs 31, 33, 72, 95. I2C4 has no BDMA on F7, so transfer_bdma reports k_no_sys.
const stm32_i2c_v2_descriptor k_stm32f746_i2c_desc{{{
    {0x40005400U, 31U},
    {0x40005800U, 33U},
    {0x40005C00U, 72U},
    {0x40006000U, 95U},
}}};

// RM0433 §2.3. I2C1 event IRQ 31, I2C2 33, I2C3 72, I2C4 95.
const stm32_i2c_v2_descriptor k_stm32h743_i2c_desc{{{
    {0x40005400U, 31U},
    {0x40005800U, 33U},
    {0x40005C00U, 72U},
    {0x58001C00U, 95U},
}}};

stm32_i2c_v2::stm32_i2c_v2(const stm32_i2c_v2_descriptor& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id,
                           stm32h7_bdma* bdma) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_bdma(bdma)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_i2c_v2::valid_id(hal::i2c_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < k_instance_count;
}

std::size_t stm32_i2c_v2::index_of(hal::i2c_id id) noexcept
{
    return static_cast<std::size_t>(id);
}

std::int32_t stm32_i2c_v2::init(const hal::i2c_config& config, std::uint32_t kernel_hz) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id) ||
        config.digital_filter_coeff > 15U)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t target = (config.speed == hal::i2c_speed::fast) ? 400000U : 100000U;
    std::uint32_t timingr = 0U;
    std::uint32_t actual = 0U;
    if (!solve_timing(kernel_hz, target, timingr, actual))
    {
        return hal::error::k_invalid;
    }

    const std::size_t idx = index_of(config.id);
    bool acquired_now = false;
    if (m_ownership != nullptr && m_ownership->verify_owner(idx, m_owner_id) != hal::error::k_ok)
    {
        const std::int32_t acq = m_ownership->acquire(idx, m_owner_id, m_env->domain);
        if (acq != hal::error::k_ok)
        {
            return acq;
        }
        acquired_now = true;
    }

    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clock_token_i2c(config.id));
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

    std::uint32_t cr1 = static_cast<std::uint32_t>(config.digital_filter_coeff) << k_cr1_dnf_shift;
    if (!config.analog_filter)
    {
        cr1 |= k_cr1_anfoff;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_cr1, 0U);
    m_env->bus->write32(base, k_timingr, timingr);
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
    m_state[idx].timingr = timingr;
    m_state[idx].scl_hz = actual;
    m_state[idx].cr1_filters = cr1;
    return hal::error::k_ok;
}

std::int32_t stm32_i2c_v2::deinit(hal::i2c_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_env->bus->write32(m_desc->instances[idx].base, k_cr1, 0U);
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

std::uint32_t stm32_i2c_v2::programmed_scl_hz(hal::i2c_id id) const noexcept
{
    if (!valid_id(id))
    {
        return 0U;
    }
    return m_state[index_of(id)].scl_hz;
}

hal::i2c_error stm32_i2c_v2::transfer(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* tx,
                                      std::size_t tx_len, std::uint8_t* rx, std::size_t rx_len,
                                      std::uint32_t max_polls) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        addr > 0x7FU || (tx_len > 0U && tx == nullptr) || (rx_len > 0U && rx == nullptr))
    {
        return hal::i2c_error::invalid;
    }
    // A zero-length read is the emulation probe: there is no byte to move.
    if (tx_len == 0U && rx_len == 0U)
    {
        return hal::i2c_error::ok;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::i2c_error::invalid;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_cr1, m_state[idx].cr1_filters | k_cr1_pe);

    auto fail = [&](hal::i2c_error err) noexcept
    {
        m_env->bus->write32(
            base, k_icr, k_icr_nackcf | k_icr_stopcf | k_icr_berrcf | k_icr_arlocf | k_icr_ovrcf);
        m_env->bus->write32(base, k_cr2, k_cr2_stop);
        m_env->bus->write32(base, k_cr1, m_state[idx].cr1_filters);
        return err;
    };

    auto run_dir = [&](bool is_read, const std::uint8_t* tx_buf, std::uint8_t* rx_buf,
                       std::size_t length, bool final_dir) noexcept -> hal::i2c_error
    {
        std::size_t done = 0U;
        while (done < length)
        {
            const std::size_t remain = length - done;
            const std::uint32_t chunk = remain > 255U ? 255U : static_cast<std::uint32_t>(remain);
            const bool last_chunk = (done + chunk) == length;
            std::uint32_t cr2 =
                (static_cast<std::uint32_t>(addr) << 1U) | (chunk << k_cr2_nbytes_shift);
            if (done == 0U)
            {
                cr2 |= k_cr2_start;
            }
            if (is_read)
            {
                cr2 |= k_cr2_rd_wrn;
            }
            if (!last_chunk)
            {
                cr2 |= k_cr2_reload;
            }
            else if (final_dir)
            {
                cr2 |= k_cr2_autoend;
            }
            m_env->bus->write32(base, k_cr2, cr2);

            for (std::uint32_t n = 0U; n < chunk; ++n)
            {
                const std::uint32_t want = is_read ? k_isr_rxne : k_isr_txis;
                const std::int32_t rc =
                    core::wait_register_bits(*m_env->bus, base, k_isr, want | k_isr_faults, want,
                                             *m_env->clock, 100000U, max_polls);
                const std::uint32_t isr = m_env->bus->read32(base, k_isr);
                if ((isr & k_isr_nackf) != 0U)
                {
                    return fail(hal::i2c_error::nack);
                }
                if ((isr & k_isr_arlo) != 0U)
                {
                    return fail(hal::i2c_error::arbitration_lost);
                }
                if ((isr & (k_isr_berr | k_isr_ovr)) != 0U || rc == hal::error::k_io)
                {
                    return fail(hal::i2c_error::bus_error);
                }
                if (rc != hal::error::k_ok)
                {
                    return fail(hal::i2c_error::timeout);
                }
                if (is_read)
                {
                    rx_buf[done + n] = m_env->bus->read8(base, k_rxdr);
                }
                else
                {
                    m_env->bus->write8(base, k_txdr, tx_buf[done + n]);
                }
            }

            if (!last_chunk)
            {
                const std::int32_t rc =
                    core::wait_register_bits(*m_env->bus, base, k_isr, k_isr_tcr | k_isr_faults,
                                             k_isr_tcr, *m_env->clock, 100000U, max_polls);
                if (rc != hal::error::k_ok)
                {
                    return fail(rc == hal::error::k_timed_out ? hal::i2c_error::timeout
                                                              : hal::i2c_error::bus_error);
                }
            }
            else if (!final_dir)
            {
                const std::int32_t rc =
                    core::wait_register_bits(*m_env->bus, base, k_isr, k_isr_tc | k_isr_faults,
                                             k_isr_tc, *m_env->clock, 100000U, max_polls);
                if (rc != hal::error::k_ok)
                {
                    return fail(rc == hal::error::k_timed_out ? hal::i2c_error::timeout
                                                              : hal::i2c_error::bus_error);
                }
            }
            done += chunk;
        }
        return hal::i2c_error::ok;
    };

    if (tx_len > 0U)
    {
        const hal::i2c_error err = run_dir(false, tx, nullptr, tx_len, rx_len == 0U);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
    }
    if (rx_len > 0U)
    {
        const hal::i2c_error err = run_dir(true, nullptr, rx, rx_len, true);
        if (err != hal::i2c_error::ok)
        {
            return err;
        }
    }

    const std::int32_t stop_rc =
        core::wait_register_bits(*m_env->bus, base, k_isr, k_isr_stopf | k_isr_faults, k_isr_stopf,
                                 *m_env->clock, 100000U, max_polls);
    if (stop_rc != hal::error::k_ok)
    {
        return fail(stop_rc == hal::error::k_timed_out ? hal::i2c_error::timeout
                                                       : hal::i2c_error::bus_error);
    }
    m_env->bus->write32(base, k_icr, k_icr_stopcf);
    m_env->bus->write32(base, k_cr1, m_state[idx].cr1_filters);
    if (m_env->bus->had_bus_fault())
    {
        return hal::i2c_error::bus_error;
    }
    return hal::i2c_error::ok;
}

hal::i2c_error stm32_i2c_v2::write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                   std::size_t length, std::uint32_t max_polls) noexcept
{
    return transfer(id, addr, data, length, nullptr, 0U, max_polls);
}

hal::i2c_error stm32_i2c_v2::read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                  std::size_t length, std::uint32_t max_polls) noexcept
{
    return transfer(id, addr, nullptr, 0U, data, length, max_polls);
}

hal::i2c_error stm32_i2c_v2::write_read(hal::i2c_id id, std::uint8_t addr,
                                        const std::uint8_t* tx_data, std::size_t tx_length,
                                        std::uint8_t* rx_data, std::size_t rx_length,
                                        std::uint32_t max_polls) noexcept
{
    return transfer(id, addr, tx_data, tx_length, rx_data, rx_length, max_polls);
}

void stm32_i2c_v2::finish_async(std::size_t idx, hal::i2c_error err) noexcept
{
    async_state& st = m_async[idx];
    st.active = false;
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->write32(base, k_cr1, m_state[idx].cr1_filters);
    m_env->bus->write32(base, k_icr, k_icr_nackcf | k_icr_stopcf | k_icr_addrcf);
    hal::i2c_callback_fn cb = st.callback;
    void* arg = st.arg;
    st.callback = nullptr;
    if (cb != nullptr)
    {
        cb(arg, err);
    }
}

void stm32_i2c_v2::arm_async_chunk(std::size_t idx) noexcept
{
    async_state& st = m_async[idx];
    const std::size_t remain = st.length - st.index;
    const std::uint32_t chunk = remain > 255U ? 255U : static_cast<std::uint32_t>(remain);
    const bool last = (st.index + chunk) == st.length;
    std::uint32_t cr2 = (static_cast<std::uint32_t>(st.addr) << 1U) | (chunk << k_cr2_nbytes_shift);
    if (st.index == 0U)
    {
        cr2 |= k_cr2_start;
    }
    if (st.is_read)
    {
        cr2 |= k_cr2_rd_wrn;
    }
    cr2 |= last ? k_cr2_autoend : k_cr2_reload;
    m_env->bus->write32(m_desc->instances[idx].base, k_cr2, cr2);
}

std::int32_t stm32_i2c_v2::write_async(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                       std::size_t length, hal::i2c_callback_fn callback,
                                       void* arg) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        m_env->irqs == nullptr || addr > 0x7FU || data == nullptr || length == 0U ||
        callback == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, hal::i2c_error::invalid);
        }
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready || m_async[idx].active)
    {
        callback(arg, hal::i2c_error::invalid);
        return m_async[idx].active ? hal::error::k_busy : hal::error::k_invalid;
    }
    async_state& st = m_async[idx];
    st.addr = addr;
    st.tx = data;
    st.rx = nullptr;
    st.length = length;
    st.index = 0U;
    st.is_read = false;
    st.callback = callback;
    st.arg = arg;
    st.active = true;
    m_env->bus->write32(m_desc->instances[idx].base, k_cr1,
                        m_state[idx].cr1_filters | k_cr1_pe | k_cr1_irq);
    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    arm_async_chunk(idx);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v2::read_async(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                      std::size_t length, hal::i2c_callback_fn callback,
                                      void* arg) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        m_env->irqs == nullptr || addr > 0x7FU || data == nullptr || length == 0U ||
        callback == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, hal::i2c_error::invalid);
        }
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready || m_async[idx].active)
    {
        callback(arg, hal::i2c_error::invalid);
        return m_async[idx].active ? hal::error::k_busy : hal::error::k_invalid;
    }
    async_state& st = m_async[idx];
    st.addr = addr;
    st.tx = nullptr;
    st.rx = data;
    st.length = length;
    st.index = 0U;
    st.is_read = true;
    st.callback = callback;
    st.arg = arg;
    st.active = true;
    m_env->bus->write32(m_desc->instances[idx].base, k_cr1,
                        m_state[idx].cr1_filters | k_cr1_pe | k_cr1_irq);
    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    arm_async_chunk(idx);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v2::slave_init(hal::i2c_id id, std::uint8_t own_addr,
                                      hal::i2c_slave_rx_callback_fn rx_callback,
                                      hal::i2c_slave_tx_callback_fn tx_callback, void* arg) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || own_addr > 0x7FU)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    m_slave[idx].rx_callback = rx_callback;
    m_slave[idx].tx_callback = tx_callback;
    m_slave[idx].arg = arg;
    m_slave[idx].active = false;
    m_slave[idx].rx_len = 0U;
    m_slave[idx].tx_len = 0U;
    m_slave[idx].tx_index = 0U;
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->bus->write32(base, k_oar1, (static_cast<std::uint32_t>(own_addr) << 1U) | k_oar1_oa1en);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v2::slave_enable(hal::i2c_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->irqs == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    m_slave[idx].active = true;
    m_slave[idx].rx_len = 0U;
    const std::uintptr_t base = m_desc->instances[idx].base;
    m_env->irqs->enable_line(m_desc->instances[idx].ev_irqn, k_i2c_nvic_priority);
    m_env->bus->write32(base, k_cr1,
                        m_state[idx].cr1_filters | k_cr1_pe | k_cr1_addrie | k_cr1_rxie |
                            k_cr1_txie | k_cr1_stopie | k_cr1_errie);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_i2c_v2::slave_disable(hal::i2c_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_slave[idx].active = false;
    m_env->bus->write32(m_desc->instances[idx].base, k_cr1, m_state[idx].cr1_filters);
    return hal::error::k_ok;
}

void stm32_i2c_v2::handle_irq(std::uint8_t index) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || index >= k_instance_count)
    {
        return;
    }
    const std::uintptr_t base = m_desc->instances[index].base;
    const std::uint32_t isr = m_env->bus->read32(base, k_isr);
    async_state& st = m_async[index];
    if (st.active)
    {
        if ((isr & k_isr_nackf) != 0U)
        {
            finish_async(index, hal::i2c_error::nack);
            return;
        }
        if ((isr & (k_isr_berr | k_isr_arlo | k_isr_ovr)) != 0U)
        {
            finish_async(index, (isr & k_isr_arlo) != 0U ? hal::i2c_error::arbitration_lost
                                                         : hal::i2c_error::bus_error);
            return;
        }
        if (!st.is_read && (isr & k_isr_txis) != 0U && st.index < st.length)
        {
            m_env->bus->write8(base, k_txdr, st.tx[st.index]);
            st.index += 1U;
        }
        if (st.is_read && (isr & k_isr_rxne) != 0U && st.index < st.length)
        {
            st.rx[st.index] = m_env->bus->read8(base, k_rxdr);
            st.index += 1U;
        }
        if ((isr & k_isr_tcr) != 0U && st.index < st.length)
        {
            arm_async_chunk(index);
        }
        if ((isr & k_isr_stopf) != 0U)
        {
            finish_async(index, hal::i2c_error::ok);
        }
        return;
    }

    slave_state& slave = m_slave[index];
    if (!slave.active)
    {
        return;
    }
    if ((isr & k_isr_addr) != 0U)
    {
        slave.rx_len = 0U;
        slave.tx_index = 0U;
        slave.tx_len = 0U;
        if ((isr & k_isr_dir) != 0U && slave.tx_callback != nullptr)
        {
            slave.tx_len = 0U;
            slave.tx_callback(slave.arg, slave.tx.data(), &slave.tx_len, k_slave_capacity);
            if (slave.tx_len > k_slave_capacity)
            {
                slave.tx_len = k_slave_capacity;
            }
        }
        m_env->bus->write32(base, k_icr, k_icr_addrcf);
    }
    if ((isr & k_isr_rxne) != 0U)
    {
        const std::uint8_t byte = m_env->bus->read8(base, k_rxdr);
        if (slave.rx_len < k_slave_capacity)
        {
            slave.rx[slave.rx_len] = byte;
            slave.rx_len += 1U;
        }
        else
        {
            m_env->bus->set_bits32(base, k_cr2, k_cr2_nack);
        }
    }
    if ((isr & k_isr_txis) != 0U)
    {
        const std::uint8_t byte =
            (slave.tx_index < slave.tx_len) ? slave.tx[slave.tx_index] : 0xFFU;
        if (slave.tx_index < slave.tx_len)
        {
            slave.tx_index += 1U;
        }
        m_env->bus->write8(base, k_txdr, byte);
    }
    if ((isr & k_isr_stopf) != 0U)
    {
        m_env->bus->write32(base, k_icr, k_icr_stopcf);
        if (slave.rx_callback != nullptr && slave.rx_len > 0U)
        {
            slave.rx_callback(slave.arg, slave.rx.data(), slave.rx_len);
        }
        slave.rx_len = 0U;
    }
}

std::int32_t stm32_i2c_v2::transfer_bdma(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                         std::size_t length, bool is_read,
                                         std::uint32_t max_polls) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        data == nullptr || length == 0U || length > 255U || max_polls == 0U)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (idx != 3U || m_bdma == nullptr)
    {
        return hal::error::k_no_sys;
    }
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->instances[idx].base;
    const std::uint32_t dma_bit = is_read ? k_cr1_rxdmaen : k_cr1_txdmaen;
    const std::uint8_t request = is_read ? k_bdma_req_i2c4_rx : k_bdma_req_i2c4_tx;
    const std::uintptr_t periph = base + (is_read ? k_rxdr : k_txdr);
    const std::int32_t armed =
        m_bdma->arm(2U, request, periph, reinterpret_cast<std::uintptr_t>(data),
                    static_cast<std::uint16_t>(length), !is_read, true);
    if (armed != hal::error::k_ok)
    {
        return armed;
    }

    m_env->bus->set_bits32(base, k_cr1, dma_bit);
    std::uint32_t cr2 = (static_cast<std::uint32_t>(addr) << 1U) |
                        (static_cast<std::uint32_t>(length) << k_cr2_nbytes_shift) | k_cr2_autoend |
                        k_cr2_start;
    if (is_read)
    {
        cr2 |= k_cr2_rd_wrn;
    }
    m_env->bus->write32(base, k_cr2, cr2);

    const std::int32_t dma_rc = m_bdma->wait(2U, max_polls);
    std::int32_t result = dma_rc;
    if (dma_rc == hal::error::k_ok)
    {
        result = hal::error::k_timed_out;
        for (std::uint32_t i = 0U; i < max_polls; ++i)
        {
            const std::uint32_t isr = m_env->bus->read32(base, k_isr);
            if ((isr & k_isr_nackf) != 0U)
            {
                result = hal::error::k_io;
                break;
            }
            if ((isr & k_isr_stopf) != 0U)
            {
                result = hal::error::k_ok;
                break;
            }
        }
    }

    m_env->bus->clear_bits32(base, k_cr1, dma_bit);
    m_env->bus->write32(base, k_icr, k_icr_stopcf | k_icr_nackcf);
    const std::int32_t rel = m_bdma->stop(2U);
    if (hal::error::device_retains_buffer(rel))
    {
        return rel;
    }
    return result;
}

} // namespace hephaestus::drivers
