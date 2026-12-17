// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/crc_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// Register offsets (RM0033 §4.4, RM0090 §4.4, RM0433 §21.4).
constexpr std::uint32_t k_crc_dr = 0x00U;
constexpr std::uint32_t k_crc_cr = 0x08U;
constexpr std::uint32_t k_crc_init = 0x10U;
constexpr std::uint32_t k_crc_pol = 0x14U;

constexpr std::uint32_t k_cr_reset = 1U << 0U;
constexpr std::uint32_t k_default_init = 0xFFFFFFFFU;
constexpr std::uint32_t k_default_poly = 0x04C11DB7U;
} // namespace

const stm32_crc_descriptor k_stm32f207_crc_desc{0x40023000U, make_clock_token(clock_domain_id::crc),
                                                false};

const stm32_crc_descriptor k_stm32f407_crc_desc{0x40023000U, make_clock_token(clock_domain_id::crc),
                                                false};

// RM0385 §6: F7 CRC adds CRC_INIT/CRC_POL and CR.POLYSIZE/REV_IN/REV_OUT, the same layout as H7.
const stm32_crc_descriptor k_stm32f746_crc_desc{0x40023000U, make_clock_token(clock_domain_id::crc),
                                                true};

const stm32_crc_descriptor k_stm32h743_crc_desc{0x58024C00U, make_clock_token(clock_domain_id::crc),
                                                true};

stm32_crc_driver::stm32_crc_driver(const stm32_crc_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership, std::size_t lease_slot,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_crc_driver::init() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    if (m_ownership != nullptr && !m_owns_lease)
    {
        const std::int32_t lease_rc = m_ownership->acquire(m_lease_slot, m_owner_id, m_env->domain);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
        m_owns_lease = true;
    }

    if (m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(m_desc->clock_token);
        if (clk_rc != hal::error::k_ok)
        {
            if (m_ownership != nullptr && m_owns_lease)
            {
                [[maybe_unused]] const std::int32_t rel =
                    m_ownership->release(m_lease_slot, m_owner_id);
                m_owns_lease = false;
            }
            return clk_rc;
        }
    }

    m_env->bus->clear_bus_fault();
    if (m_desc->has_programmable_init_poly)
    {
        m_env->bus->write32(m_desc->base, k_crc_pol, k_default_poly);
        m_env->bus->write32(m_desc->base, k_crc_init, k_default_init);
        m_env->bus->write32(m_desc->base, k_crc_cr, 0U);
    }
    m_env->bus->write32(m_desc->base, k_crc_cr, k_cr_reset);

    if (m_env->bus->had_bus_fault())
    {
        if (m_ownership != nullptr && m_owns_lease)
        {
            [[maybe_unused]] const std::int32_t rel =
                m_ownership->release(m_lease_slot, m_owner_id);
            m_owns_lease = false;
        }
        return hal::error::k_io;
    }

    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_crc_driver::deinit() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    std::int32_t rc = hal::error::k_ok;
    if (m_env->clocks != nullptr && m_initialized)
    {
        rc = m_env->clocks->disable_peripheral(m_desc->clock_token);
    }

    m_initialized = false;
    if (m_ownership != nullptr && m_owns_lease)
    {
        const std::int32_t rel_rc = m_ownership->release(m_lease_slot, m_owner_id);
        m_owns_lease = false;
        if (rc == hal::error::k_ok)
        {
            rc = rel_rc;
        }
    }
    return rc;
}

bool stm32_crc_driver::is_initialized() const noexcept
{
    return m_initialized;
}

std::int32_t stm32_crc_driver::reset() noexcept
{
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_crc_cr, k_cr_reset);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

core::result<std::uint32_t> stm32_crc_driver::accumulate(std::uint32_t word) noexcept
{
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return core::err(hal::error::k_invalid);
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_crc_dr, word);
    const std::uint32_t out = m_env->bus->read32(m_desc->base, k_crc_dr);
    if (m_env->bus->had_bus_fault())
    {
        return core::err(hal::error::k_io);
    }
    return out;
}

core::result<std::uint32_t> stm32_crc_driver::compute(const std::uint32_t* data,
                                                      std::uint32_t word_count) noexcept
{
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return core::err(hal::error::k_invalid);
    }
    if (data == nullptr && word_count > 0U)
    {
        return core::err(hal::error::k_invalid);
    }

    const std::int32_t rst = reset();
    if (rst != hal::error::k_ok)
    {
        return core::err(rst);
    }

    for (std::uint32_t i = 0U; i < word_count; ++i)
    {
        m_env->bus->write32(m_desc->base, k_crc_dr, data[i]);
        if (m_env->bus->had_bus_fault())
        {
            return core::err(hal::error::k_io);
        }
    }

    const std::uint32_t out = m_env->bus->read32(m_desc->base, k_crc_dr);
    if (m_env->bus->had_bus_fault())
    {
        return core::err(hal::error::k_io);
    }
    return out;
}

} // namespace hephaestus::drivers
