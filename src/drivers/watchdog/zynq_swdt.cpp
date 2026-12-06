// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/watchdog_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// UG585 §8.4 / B.31 System Watchdog Timer register offsets and keys.
constexpr std::uint32_t k_swdt_mode = 0x00U;
constexpr std::uint32_t k_swdt_control = 0x04U;
constexpr std::uint32_t k_swdt_restart = 0x08U;
constexpr std::uint32_t k_swdt_status = 0x0CU;

constexpr std::uint32_t k_slcr_lock = 0x004U;
constexpr std::uint32_t k_slcr_unlock = 0x008U;
constexpr std::uint32_t k_slcr_lock_key = 0x0000767BU;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0DU;
constexpr std::uint32_t k_slcr_wdt_clk_sel = 0x304U;

constexpr std::uint32_t k_zkey = 0xABCU << 12U;
constexpr std::uint32_t k_ckey = 0x248U << 14U;
constexpr std::uint32_t k_restart_key = 0x1999U;

constexpr std::uint32_t k_mode_irqln = 0x3U << 7U;
constexpr std::uint32_t k_mode_rstln = 0x4U << 4U; // UG585 B.31 reserved[6:4] reset value 0x4
constexpr std::uint32_t k_mode_wden = 1U << 0U;
constexpr std::uint32_t k_mode_rsten = 1U << 1U;
constexpr std::uint32_t k_mode_irqen = 1U << 2U;

constexpr std::uint16_t k_max_crv = 0x0FFFU;

[[nodiscard]] std::uint32_t map_clk_sel(hal::watchdog_prescaler prescaler) noexcept
{
    switch (prescaler)
    {
        case hal::watchdog_prescaler::div4:
        case hal::watchdog_prescaler::div8: return 0U; // /8
        case hal::watchdog_prescaler::div16:
        case hal::watchdog_prescaler::div32:
        case hal::watchdog_prescaler::div64: return 1U;  // /64
        case hal::watchdog_prescaler::div128: return 2U; // /512
        case hal::watchdog_prescaler::div256:
        default: return 3U; // /4096
    }
}
} // namespace

const zynq_swdt_descriptor k_zynq7000_swdt_desc{0xF8005000U, 0xF8000000U,
                                                make_clock_token(clock_domain_id::watchdog)};

zynq_swdt_driver::zynq_swdt_driver(const zynq_swdt_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership, std::size_t lease_slot,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

std::int32_t zynq_swdt_driver::init(const hal::watchdog_config& config, bool enable_reset,
                                    bool enable_irq) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (static_cast<std::uint8_t>(config.prescaler) >
            static_cast<std::uint8_t>(hal::watchdog_prescaler::div256) ||
        config.reload_value > k_max_crv)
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

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        // Disable counter before changing clock source / reload (UG585 §8.4.5).
        m_env->bus->write32(m_desc->base, k_swdt_mode, k_zkey);

        m_env->bus->write32(m_desc->slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        m_env->bus->write32(m_desc->slcr_base, k_slcr_wdt_clk_sel, 0U); // CPU_1x
        m_env->bus->write32(m_desc->slcr_base, k_slcr_lock, k_slcr_lock_key);

        const std::uint32_t crv = static_cast<std::uint32_t>(config.reload_value) & k_max_crv;
        const std::uint32_t clksel = map_clk_sel(config.prescaler);
        m_env->bus->write32(m_desc->base, k_swdt_control, k_ckey | (crv << 2U) | clksel);

        std::uint32_t mode = k_zkey | k_mode_irqln | k_mode_rstln | k_mode_wden;
        if (enable_reset)
        {
            mode |= k_mode_rsten;
        }
        if (enable_irq)
        {
            mode |= k_mode_irqen;
        }
        m_env->bus->write32(m_desc->base, k_swdt_mode, mode);
        m_env->bus->write32(m_desc->base, k_swdt_restart, k_restart_key);
    }

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t zynq_swdt_driver::feed() noexcept
{
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_swdt_restart, k_restart_key);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_swdt_driver::stop() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_swdt_mode, k_zkey);
    m_initialized = false;

    std::int32_t rc = m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
    if (m_ownership != nullptr && m_owns_lease)
    {
        const std::int32_t rel = m_ownership->release(m_lease_slot, m_owner_id);
        m_owns_lease = false;
        if (rc == hal::error::k_ok)
        {
            rc = rel;
        }
    }
    return rc;
}

bool zynq_swdt_driver::is_expired() const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return false;
    }
    return (m_env->bus->read32(m_desc->base, k_swdt_status) & 1U) != 0U;
}

bool zynq_swdt_driver::is_initialized() const noexcept
{
    return m_initialized;
}

} // namespace hephaestus::drivers
