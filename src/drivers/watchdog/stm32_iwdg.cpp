// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/watchdog_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0033 §19.4, RM0090 §21.4, RM0433 §45.4.
constexpr std::uint32_t k_iwdg_kr = 0x00U;
constexpr std::uint32_t k_iwdg_pr = 0x04U;
constexpr std::uint32_t k_iwdg_rlr = 0x08U;
constexpr std::uint32_t k_iwdg_sr = 0x0CU;

constexpr std::uint32_t k_key_unlock = 0x5555U;
constexpr std::uint32_t k_key_reload = 0xAAAAU;
constexpr std::uint32_t k_key_start = 0xCCCCU;

constexpr std::uint32_t k_sr_pvu = 1U << 0U;
constexpr std::uint32_t k_sr_rvu = 1U << 1U;
constexpr std::uint16_t k_max_reload = 0x0FFFU;
} // namespace

const stm32_iwdg_descriptor k_stm32f207_iwdg_desc{0x40003000U, 50000U, 1000000U};
const stm32_iwdg_descriptor k_stm32f407_iwdg_desc{0x40003000U, 50000U, 1000000U};
// RM0385 §25: IWDG at 0x40003000. F7 adds IWDG_WINR; the reset value disables the window.
const stm32_iwdg_descriptor k_stm32f746_iwdg_desc{0x40003000U, 50000U, 1000000U};
const stm32_iwdg_descriptor k_stm32h743_iwdg_desc{0x58004800U, 50000U, 1000000U};

stm32_iwdg_driver::stm32_iwdg_driver(const stm32_iwdg_descriptor& desc, core::environment& env,
                                     core::ownership_registry* ownership, std::size_t lease_slot,
                                     std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_iwdg_driver::init(const hal::watchdog_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr || m_env->clock == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (static_cast<std::uint8_t>(config.prescaler) >
            static_cast<std::uint8_t>(hal::watchdog_prescaler::div256) ||
        config.reload_value > k_max_reload)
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
    m_env->bus->write32(m_desc->base, k_iwdg_kr, k_key_unlock);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    std::int32_t wait_rc =
        core::wait_register_bits(*m_env->bus, m_desc->base, k_iwdg_sr, k_sr_pvu, 0U, *m_env->clock,
                                 m_desc->sync_timeout_us, m_desc->max_polls);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }

    m_env->bus->write32(m_desc->base, k_iwdg_pr, static_cast<std::uint32_t>(config.prescaler));
    wait_rc = core::wait_register_bits(*m_env->bus, m_desc->base, k_iwdg_sr, k_sr_rvu, 0U,
                                       *m_env->clock, m_desc->sync_timeout_us, m_desc->max_polls);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }

    m_env->bus->write32(m_desc->base, k_iwdg_rlr, static_cast<std::uint32_t>(config.reload_value));
    m_env->bus->write32(m_desc->base, k_iwdg_kr, k_key_reload);
    m_env->bus->write32(m_desc->base, k_iwdg_kr, k_key_start);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_iwdg_driver::feed() noexcept
{
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_iwdg_kr, k_key_reload);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_iwdg_driver::release() noexcept
{
    if (m_ownership == nullptr || !m_owns_lease)
    {
        m_initialized = false;
        return hal::error::k_ok;
    }
    m_initialized = false;
    m_owns_lease = false;
    return m_ownership->release(m_lease_slot, m_owner_id);
}

bool stm32_iwdg_driver::is_initialized() const noexcept
{
    return m_initialized;
}

} // namespace hephaestus::drivers
