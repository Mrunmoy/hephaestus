// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file ownership.hpp
/// @brief Explicit peripheral ownership, contention detection, and domain isolation contracts.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::core
{

inline constexpr std::uint32_t k_unowned = 0U;
inline constexpr std::uint32_t k_kernel_owner = 1U;

/// @brief One slot in a static peripheral ownership table.
struct ownership_slot
{
    std::uint32_t owner{k_unowned};
    execution_domain domain{execution_domain::bare_metal};
};

/// @brief Abstract peripheral ownership registry seam.
class ownership_registry
{
public:
    [[nodiscard]] virtual std::size_t capacity() const noexcept = 0;

    [[nodiscard]] virtual std::int32_t acquire(std::size_t instance, std::uint32_t owner,
                                               execution_domain domain) noexcept = 0;

    [[nodiscard]] virtual std::int32_t release(std::size_t instance,
                                               std::uint32_t owner) noexcept = 0;

    [[nodiscard]] virtual std::int32_t verify_owner(std::size_t instance,
                                                    std::uint32_t owner) const noexcept = 0;

    [[nodiscard]] virtual std::uint32_t owner_of(std::size_t instance) const noexcept = 0;
    [[nodiscard]] virtual std::size_t active_count() const noexcept = 0;

protected:
    ~ownership_registry() noexcept = default;
};

/// @brief Non-owning span-backed implementation of @ref ownership_registry.
class span_ownership_registry final : public ownership_registry
{
public:
    span_ownership_registry(ownership_slot* slots, std::size_t count,
                            irq_guard_policy& guard) noexcept;

    [[nodiscard]] std::size_t capacity() const noexcept override;
    [[nodiscard]] std::int32_t acquire(std::size_t instance, std::uint32_t owner,
                                       execution_domain domain) noexcept override;
    [[nodiscard]] std::int32_t release(std::size_t instance, std::uint32_t owner) noexcept override;
    [[nodiscard]] std::int32_t verify_owner(std::size_t instance,
                                            std::uint32_t owner) const noexcept override;
    [[nodiscard]] std::uint32_t owner_of(std::size_t instance) const noexcept override;
    [[nodiscard]] std::size_t active_count() const noexcept override;

private:
    ownership_slot* m_slots{nullptr};
    std::size_t m_count{0U};
    irq_guard_policy& m_guard;
};

/// @brief Fixed-capacity ownership table storing @p MaxInstances slots inline (zero heap).
template <std::size_t MaxInstances>
class ownership_table final : public ownership_registry
{
public:
    static_assert(MaxInstances > 0U, "ownership_table requires at least one slot");

    explicit ownership_table(irq_guard_policy& guard) noexcept
        : m_impl(m_slots.data(), m_slots.size(), guard)
    {
    }

    [[nodiscard]] std::size_t capacity() const noexcept override
    {
        return m_impl.capacity();
    }

    [[nodiscard]] std::int32_t acquire(std::size_t instance, std::uint32_t owner,
                                       execution_domain domain) noexcept override
    {
        return m_impl.acquire(instance, owner, domain);
    }

    [[nodiscard]] std::int32_t release(std::size_t instance, std::uint32_t owner) noexcept override
    {
        return m_impl.release(instance, owner);
    }

    [[nodiscard]] std::int32_t verify_owner(std::size_t instance,
                                            std::uint32_t owner) const noexcept override
    {
        return m_impl.verify_owner(instance, owner);
    }

    [[nodiscard]] std::uint32_t owner_of(std::size_t instance) const noexcept override
    {
        return m_impl.owner_of(instance);
    }

    [[nodiscard]] std::size_t active_count() const noexcept override
    {
        return m_impl.active_count();
    }

private:
    std::array<ownership_slot, MaxInstances> m_slots{};
    span_ownership_registry m_impl;
};

/// @brief Move-only RAII lease releasing an owned peripheral slot automatically on scope exit.
class scoped_lease
{
public:
    scoped_lease() noexcept = default;
    ~scoped_lease() noexcept;

    scoped_lease(const scoped_lease&) = delete;
    scoped_lease& operator=(const scoped_lease&) = delete;

    scoped_lease(scoped_lease&& other) noexcept;
    scoped_lease& operator=(scoped_lease&& other) noexcept;

    [[nodiscard]] static std::int32_t acquire(ownership_registry& registry, std::size_t instance,
                                              std::uint32_t owner, execution_domain domain,
                                              scoped_lease& out_lease) noexcept;

    [[nodiscard]] std::int32_t release() noexcept;
    [[nodiscard]] bool is_active() const noexcept;
    [[nodiscard]] std::size_t instance() const noexcept;
    [[nodiscard]] std::uint32_t owner() const noexcept;

private:
    scoped_lease(ownership_registry* registry, std::size_t instance, std::uint32_t owner) noexcept;

    ownership_registry* m_registry{nullptr};
    std::size_t m_instance{0U};
    std::uint32_t m_owner{k_unowned};
    bool m_active{false};
};

} // namespace hephaestus::core
