// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/i2c_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── Cadence I2C registers (UG585 Ch. 20 / App. B.20 / EN247) ─
constexpr std::uint32_t k_cr = 0x00U;
constexpr std::uint32_t k_sr = 0x04U;
constexpr std::uint32_t k_addr = 0x08U;
constexpr std::uint32_t k_data = 0x0CU;
constexpr std::uint32_t k_isr = 0x10U;
constexpr std::uint32_t k_xfer_size = 0x14U;
constexpr std::uint32_t k_timeout_reg = 0x1CU;
constexpr std::uint32_t k_ier = 0x24U;
constexpr std::uint32_t k_idr = 0x28U;

constexpr std::uint32_t k_cr_rw = 1U << 0U;
constexpr std::uint32_t k_cr_master = 1U << 1U;
constexpr std::uint32_t k_cr_nea = 1U << 2U;
constexpr std::uint32_t k_cr_ack_en = 1U << 3U;
constexpr std::uint32_t k_cr_clear_fifo = 1U << 6U;
constexpr std::uint32_t k_cr_div_b_shift = 8U;
constexpr std::uint32_t k_cr_div_a_shift = 14U;

constexpr std::uint32_t k_sr_rx_dv = 1U << 5U;
constexpr std::uint32_t k_sr_tx_dv = 1U << 6U;

constexpr std::uint32_t k_isr_comp = 1U << 0U;
constexpr std::uint32_t k_isr_nack = 1U << 2U;
constexpr std::uint32_t k_isr_to = 1U << 3U;
constexpr std::uint32_t k_isr_arb_lost = 1U << 9U;
constexpr std::uint32_t k_ier_comp_mask = 0x2FFU;
constexpr std::uint8_t k_i2c_gic_priority = 0xA0U;

[[nodiscard]] hal::i2c_error decode_isr_error(std::uint32_t isr) noexcept
{
    if ((isr & k_isr_nack) != 0U)
    {
        return hal::i2c_error::nack;
    }
    if ((isr & k_isr_arb_lost) != 0U)
    {
        return hal::i2c_error::arbitration_lost;
    }
    if ((isr & k_isr_to) != 0U)
    {
        return hal::i2c_error::timeout;
    }
    return hal::i2c_error::bus_error;
}

} // namespace

const cadence_i2c_descriptor k_zynq7000_i2c_desc{
    {{
        {0xE0004000U, 57U},
        {0xE0005000U, 80U},
    }},
    90000U,
    384000U,
};

cadence_i2c::cadence_i2c(const cadence_i2c_descriptor& desc, core::environment& env,
                         core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t cadence_i2c::instance_of(hal::i2c_id id) noexcept
{
    switch (id)
    {
        case hal::i2c_id::i2c1: return 0;
        case hal::i2c_id::i2c2: return 1;
        default: return -1;
    }
}

bool cadence_i2c::compute_divisors(std::uint32_t cpu_1x_hz, std::uint32_t max_scl_hz,
                                   std::uint32_t& out_div_a, std::uint32_t& out_div_b) noexcept
{
    if (cpu_1x_hz == 0U || max_scl_hz == 0U)
    {
        return false;
    }

    // UG585 §20.2.5: SCL = CPU_1x / (22 * (div_a + 1) * (div_b + 1)), div_a in [0..3], div_b in
    // [0..63].
    std::uint32_t best_scl = 0U;
    bool found = false;
    for (std::uint32_t da = 0U; da <= 3U; ++da)
    {
        for (std::uint32_t db = 0U; db <= 63U; ++db)
        {
            const std::uint64_t denom =
                22ULL * static_cast<std::uint64_t>(da + 1U) * static_cast<std::uint64_t>(db + 1U);
            const std::uint64_t scl = static_cast<std::uint64_t>(cpu_1x_hz) / denom;
            if (scl > 0U && scl <= max_scl_hz && scl > best_scl)
            {
                best_scl = static_cast<std::uint32_t>(scl);
                out_div_a = da;
                out_div_b = db;
                found = true;
            }
        }
    }
    return found;
}

void cadence_i2c::abort_and_clear_fifo(std::uintptr_t base) noexcept
{
    m_env->bus->set_bits32(base, k_cr, k_cr_clear_fifo);
    const std::uint32_t isr = m_env->bus->read32(base, k_isr);
    if (isr != 0U)
    {
        m_env->bus->write32(base, k_isr, isr);
    }
}

hal::i2c_error cadence_i2c::wait_comp_or_error(std::uint8_t inst, std::uintptr_t base,
                                               std::uint32_t max_polls) noexcept
{
    m_latched_isr[inst] = 0U;
    for (std::uint32_t i = 0U; i < max_polls; ++i)
    {
        std::uint32_t v = m_latched_isr[inst];
        if (v == 0U)
        {
            v = m_env->bus->read32(base, k_isr);
        }
        if (m_env->bus->had_bus_fault())
        {
            return hal::i2c_error::bus_error;
        }
        if ((v & (k_isr_nack | k_isr_arb_lost | k_isr_to)) != 0U)
        {
            if (m_latched_isr[inst] == 0U)
            {
                m_env->bus->write32(base, k_isr, v);
            }
            return decode_isr_error(v);
        }
        if ((v & k_isr_comp) != 0U)
        {
            if (m_latched_isr[inst] == 0U)
            {
                m_env->bus->write32(base, k_isr, v);
            }
            return hal::i2c_error::ok;
        }
    }
    return hal::i2c_error::timeout;
}

std::int32_t cadence_i2c::init(const hal::i2c_config& config, std::uint32_t cpu_1x_hz) noexcept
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

    const std::uint32_t clk_token = clock_token_i2c(config.id);
    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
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

    const std::uint32_t effective_clk =
        (cpu_1x_hz > 0U) ? cpu_1x_hz : m_env->clocks->peripheral_clock_hz(clk_token);
    const std::uint32_t target_cap = (config.speed == hal::i2c_speed::fast)
                                         ? m_desc->max_fast_scl_hz
                                         : m_desc->max_standard_scl_hz;

    std::uint32_t div_a = 0U;
    std::uint32_t div_b = 0U;
    if (!compute_divisors(effective_clk, target_cap, div_a, div_b))
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(inst, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->instances[inst].base;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_cr, 0U);
    const std::uint32_t stale = m_env->bus->read32(base, k_isr);
    m_env->bus->write32(base, k_isr, stale);
    m_env->bus->write32(base, k_timeout_reg, 0xFFU);
    m_env->bus->write32(base, k_cr,
                        k_cr_clear_fifo | k_cr_master | k_cr_ack_en | k_cr_nea |
                            (div_a << k_cr_div_a_shift) | (div_b << k_cr_div_b_shift));

    m_env->bus->write32(base, k_idr, k_ier_comp_mask);
    m_env->bus->write32(base, k_ier, k_ier_comp_mask);
    m_env->irqs->enable_line(m_desc->instances[inst].gic_id, k_i2c_gic_priority);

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

    m_scl_hz[inst] = effective_clk / (22U * (div_a + 1U) * (div_b + 1U));
    m_irq_on[inst] = true;
    m_ready[inst] = true;
    return hal::error::k_ok;
}

std::int32_t cadence_i2c::deinit(hal::i2c_id id) noexcept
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
    m_env->bus->write32(base, k_idr, k_ier_comp_mask);
    m_env->bus->write32(base, k_cr, k_cr_clear_fifo);
    m_env->irqs->disable_line(m_desc->instances[inst].gic_id);
    m_irq_on[inst] = false;
    m_ready[inst] = false;
    m_scl_hz[inst] = 0U;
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

hal::i2c_error cadence_i2c::write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                  std::size_t length, std::uint32_t max_polls) noexcept
{
    const std::int32_t inst_s = instance_of(id);
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || inst_s < 0 ||
        !m_ready[static_cast<std::size_t>(inst_s)] || addr > 0x7FU ||
        length > k_max_transfer_bytes || (length > 0U && data == nullptr))
    {
        return hal::i2c_error::invalid;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;
    m_env->bus->clear_bus_fault();
    abort_and_clear_fifo(base);

    std::uint32_t cr = m_env->bus->read32(base, k_cr);
    cr = (cr & ~k_cr_rw) | k_cr_clear_fifo | k_cr_master | k_cr_ack_en | k_cr_nea;
    m_env->bus->write32(base, k_cr, cr);
    m_env->bus->write32(base, k_xfer_size, static_cast<std::uint32_t>(length));

    for (std::size_t i = 0U; i < length; ++i)
    {
        bool room = false;
        for (std::uint32_t s = 0U; s < max_polls; ++s)
        {
            if ((m_env->bus->read32(base, k_sr) & k_sr_tx_dv) == 0U)
            {
                room = true;
                break;
            }
            if (m_env->bus->had_bus_fault())
            {
                abort_and_clear_fifo(base);
                return hal::i2c_error::bus_error;
            }
        }
        if (!room)
        {
            // DRV-05: abort before writing I2C_ADDR so stale partial bytes are never sent on bus.
            abort_and_clear_fifo(base);
            return hal::i2c_error::timeout;
        }
        m_env->bus->write32(base, k_data, data[i]);
    }

    m_env->bus->write32(base, k_addr, static_cast<std::uint32_t>(addr) & 0x7FU);
    const hal::i2c_error err = wait_comp_or_error(inst, base, max_polls);
    abort_and_clear_fifo(base);
    return err;
}

hal::i2c_error cadence_i2c::read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                 std::size_t length, std::uint32_t max_polls) noexcept
{
    const std::int32_t inst_s = instance_of(id);
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || inst_s < 0 ||
        !m_ready[static_cast<std::size_t>(inst_s)] || addr > 0x7FU || length == 0U ||
        length > k_max_transfer_bytes || data == nullptr)
    {
        return hal::i2c_error::invalid;
    }

    const auto inst = static_cast<std::uint8_t>(inst_s);
    const std::uintptr_t base = m_desc->instances[inst].base;
    m_env->bus->clear_bus_fault();
    abort_and_clear_fifo(base);

    const std::uint32_t cr = m_env->bus->read32(base, k_cr) | k_cr_clear_fifo | k_cr_master |
                             k_cr_ack_en | k_cr_nea | k_cr_rw;
    m_env->bus->write32(base, k_cr, cr);
    m_env->bus->write32(base, k_xfer_size, static_cast<std::uint32_t>(length));
    m_env->bus->write32(base, k_addr, static_cast<std::uint32_t>(addr) & 0x7FU);

    m_latched_isr[inst] = 0U;
    for (std::size_t i = 0U; i < length; ++i)
    {
        bool got = false;
        for (std::uint32_t s = 0U; s < max_polls; ++s)
        {
            std::uint32_t isr = m_latched_isr[inst];
            if (isr == 0U)
            {
                isr = m_env->bus->read32(base, k_isr);
            }
            if (m_env->bus->had_bus_fault())
            {
                abort_and_clear_fifo(base);
                return hal::i2c_error::bus_error;
            }
            if ((isr & (k_isr_nack | k_isr_arb_lost | k_isr_to)) != 0U)
            {
                abort_and_clear_fifo(base);
                return decode_isr_error(isr);
            }
            if ((m_env->bus->read32(base, k_sr) & k_sr_rx_dv) != 0U)
            {
                data[i] = static_cast<std::uint8_t>(m_env->bus->read32(base, k_data) & 0xFFU);
                got = true;
                break;
            }
        }
        if (!got)
        {
            abort_and_clear_fifo(base);
            return hal::i2c_error::timeout;
        }
    }

    abort_and_clear_fifo(base);
    return hal::i2c_error::ok;
}

hal::i2c_error cadence_i2c::write_read(hal::i2c_id id, std::uint8_t addr,
                                       const std::uint8_t* tx_data, std::size_t tx_length,
                                       std::uint8_t* rx_data, std::size_t rx_length,
                                       std::uint32_t max_polls) noexcept
{
    const hal::i2c_error wr = write(id, addr, tx_data, tx_length, max_polls);
    if (wr != hal::i2c_error::ok)
    {
        return wr;
    }
    return read(id, addr, rx_data, rx_length, max_polls);
}

std::int32_t cadence_i2c::write_async(hal::i2c_id /* id */, std::uint8_t /* addr */,
                                      const std::uint8_t* /* data */, std::size_t /* length */,
                                      hal::i2c_callback_fn callback, void* arg) noexcept
{
    if (callback != nullptr)
    {
        callback(arg, hal::i2c_error::invalid);
    }
    return hal::error::k_no_sys;
}

std::int32_t cadence_i2c::read_async(hal::i2c_id /* id */, std::uint8_t /* addr */,
                                     std::uint8_t* /* data */, std::size_t /* length */,
                                     hal::i2c_callback_fn callback, void* arg) noexcept
{
    if (callback != nullptr)
    {
        callback(arg, hal::i2c_error::invalid);
    }
    return hal::error::k_no_sys;
}

std::int32_t cadence_i2c::slave_init(hal::i2c_id /* id */, std::uint8_t /* own_addr */,
                                     hal::i2c_slave_rx_callback_fn /* rx_callback */,
                                     hal::i2c_slave_tx_callback_fn /* tx_callback */,
                                     void* /* arg */) noexcept
{
    return hal::error::k_no_sys;
}

std::uint32_t cadence_i2c::programmed_scl_hz(hal::i2c_id id) const noexcept
{
    const std::int32_t inst = instance_of(id);
    return (inst >= 0) ? m_scl_hz[static_cast<std::size_t>(inst)] : 0U;
}

bool cadence_i2c::handle_irq_by_gic_id(std::uint32_t gic_id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return false;
    }
    for (std::uint8_t inst = 0U; inst < 2U; ++inst)
    {
        if (m_desc->instances[inst].gic_id == gic_id)
        {
            if (!m_irq_on[inst])
            {
                return false;
            }
            const std::uintptr_t base = m_desc->instances[inst].base;
            const std::uint32_t isr = m_env->bus->read32(base, k_isr);
            if (isr == 0U)
            {
                return false;
            }
            m_env->bus->write32(base, k_isr, isr);
            m_latched_isr[inst] |= isr;
            return true;
        }
    }
    return false;
}

} // namespace hephaestus::drivers
