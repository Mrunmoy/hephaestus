// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/ownership.hpp"

namespace hephaestus::core
{

span_ownership_registry::span_ownership_registry(ownership_slot* slots, std::size_t count,
                                                 irq_guard_policy& guard) noexcept
    : m_slots(slots)
    , m_count(slots == nullptr ? 0U : count)
    , m_guard(guard)
{
}

std::size_t span_ownership_registry::capacity() const noexcept
{
    return m_count;
}

std::int32_t span_ownership_registry::acquire(std::size_t instance, std::uint32_t owner,
                                              execution_domain domain) noexcept
{
    if (instance >= m_count || owner == k_unowned)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const irq_lock_guard lock(m_guard);
    ownership_slot& slot = m_slots[instance];
    if (slot.owner != k_unowned)
    {
        return ::hephaestus::hal::error::k_busy;
    }
    slot.owner = owner;
    slot.domain = domain;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t span_ownership_registry::release(std::size_t instance, std::uint32_t owner) noexcept
{
    if (instance >= m_count || owner == k_unowned)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const irq_lock_guard lock(m_guard);
    ownership_slot& slot = m_slots[instance];
    if (slot.owner == k_unowned)
    {
        return ::hephaestus::hal::error::k_no_entry;
    }
    if (slot.owner != owner)
    {
        return ::hephaestus::hal::error::k_perm;
    }
    slot.owner = k_unowned;
    slot.domain = execution_domain::bare_metal;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t span_ownership_registry::verify_owner(std::size_t instance,
                                                   std::uint32_t owner) const noexcept
{
    if (instance >= m_count || owner == k_unowned)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const irq_lock_guard lock(m_guard);
    const ownership_slot& slot = m_slots[instance];
    if (slot.owner == k_unowned)
    {
        return ::hephaestus::hal::error::k_no_entry;
    }
    if (slot.owner != owner)
    {
        return ::hephaestus::hal::error::k_perm;
    }
    return ::hephaestus::hal::error::k_ok;
}

std::uint32_t span_ownership_registry::owner_of(std::size_t instance) const noexcept
{
    if (instance >= m_count)
    {
        return k_unowned;
    }

    const irq_lock_guard lock(m_guard);
    return m_slots[instance].owner;
}

std::size_t span_ownership_registry::active_count() const noexcept
{
    const irq_lock_guard lock(m_guard);
    std::size_t count = 0U;
    for (std::size_t i = 0U; i < m_count; ++i)
    {
        if (m_slots[i].owner != k_unowned)
        {
            ++count;
        }
    }
    return count;
}

// ── scoped_lease ─────────────────────────────────────────────
scoped_lease::scoped_lease(ownership_registry* registry, std::size_t instance,
                           std::uint32_t owner) noexcept
    : m_registry(registry)
    , m_instance(instance)
    , m_owner(owner)
    , m_active(registry != nullptr && owner != k_unowned)
{
}

scoped_lease::~scoped_lease() noexcept
{
    if (m_active && m_registry != nullptr)
    {
        if (m_registry->release(m_instance, m_owner) == ::hephaestus::hal::error::k_ok)
        {
            m_active = false;
        }
    }
}

scoped_lease::scoped_lease(scoped_lease&& other) noexcept
    : m_registry(other.m_registry)
    , m_instance(other.m_instance)
    , m_owner(other.m_owner)
    , m_active(other.m_active)
{
    other.m_registry = nullptr;
    other.m_owner = k_unowned;
    other.m_active = false;
}

scoped_lease& scoped_lease::operator=(scoped_lease&& other) noexcept
{
    if (this != &other)
    {
        if (m_active && m_registry != nullptr)
        {
            if (m_registry->release(m_instance, m_owner) != ::hephaestus::hal::error::k_ok)
            {
                return *this;
            }
        }
        m_registry = other.m_registry;
        m_instance = other.m_instance;
        m_owner = other.m_owner;
        m_active = other.m_active;
        other.m_registry = nullptr;
        other.m_owner = k_unowned;
        other.m_active = false;
    }
    return *this;
}

std::int32_t scoped_lease::acquire(ownership_registry& registry, std::size_t instance,
                                   std::uint32_t owner, execution_domain domain,
                                   scoped_lease& out_lease) noexcept
{
    if (out_lease.m_active)
    {
        return ::hephaestus::hal::error::k_busy;
    }
    const std::int32_t status = registry.acquire(instance, owner, domain);
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }
    out_lease = scoped_lease(&registry, instance, owner);
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t scoped_lease::release() noexcept
{
    if (!m_active || m_registry == nullptr)
    {
        return ::hephaestus::hal::error::k_no_entry;
    }
    const std::int32_t status = m_registry->release(m_instance, m_owner);
    if (status == ::hephaestus::hal::error::k_ok)
    {
        m_active = false;
        m_registry = nullptr;
        m_owner = k_unowned;
    }
    return status;
}

bool scoped_lease::is_active() const noexcept
{
    return m_active;
}

std::size_t scoped_lease::instance() const noexcept
{
    return m_instance;
}

std::uint32_t scoped_lease::owner() const noexcept
{
    return m_owner;
}

} // namespace hephaestus::core
