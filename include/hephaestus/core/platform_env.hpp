// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file platform_env.hpp
/// @brief Dependency-injection seams separating hardware drivers from OS, IRQ, clock, and cache
///        policies across bare-metal, RTOS, and authorised user-space execution.

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::core
{

/// @brief Execution privilege level of the environment instantiating the driver.
enum class execution_domain : std::uint8_t
{
    bare_metal = 0U,
    rtos_kernel = 1U,
    authorized_userspace = 2U
};

/// @brief Critical-section lock/unlock seam (IRQ mask on bare-metal/RTOS, mutex on host).
class irq_guard_policy
{
public:
    [[nodiscard]] virtual std::uint32_t lock() noexcept = 0;
    virtual void unlock(std::uint32_t state) noexcept = 0;

protected:
    ~irq_guard_policy() noexcept = default;
};

/// @brief No-op critical section for single-threaded or unprivileged polling contexts.
class null_irq_guard final : public irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override;
    void unlock(std::uint32_t state) noexcept override;
};

/// @brief RAII scope guard entering an @ref irq_guard_policy on construction.
class irq_lock_guard
{
public:
    explicit irq_lock_guard(irq_guard_policy& policy) noexcept
        : m_policy(policy)
        , m_state(m_policy.lock())
    {
    }

    ~irq_lock_guard() noexcept
    {
        m_policy.unlock(m_state);
    }

    irq_lock_guard(const irq_lock_guard&) = delete;
    irq_lock_guard& operator=(const irq_lock_guard&) = delete;
    irq_lock_guard(irq_lock_guard&&) = delete;
    irq_lock_guard& operator=(irq_lock_guard&&) = delete;

private:
    irq_guard_policy& m_policy;
    std::uint32_t m_state;
};

/// @brief Interrupt controller line enable/disable seam (NVIC / GIC / user no-op).
class irq_controller
{
public:
    virtual void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept = 0;
    virtual void disable_line(std::uint32_t irq) noexcept = 0;

protected:
    ~irq_controller() noexcept = default;
};

/// @brief No-op IRQ line controller for user-space or polled drivers.
class null_irq_controller final : public irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override;
    void disable_line(std::uint32_t irq) noexcept override;
};

/// @brief Peripheral clock gating and clock-frequency query seam.
class clock_gate
{
public:
    [[nodiscard]] virtual std::int32_t enable_peripheral(std::uint32_t token) noexcept = 0;
    [[nodiscard]] virtual std::int32_t disable_peripheral(std::uint32_t token) noexcept = 0;
    [[nodiscard]] virtual std::uint32_t peripheral_clock_hz(std::uint32_t token) const noexcept = 0;

protected:
    ~clock_gate() noexcept = default;
};

/// @brief Unconfigured clock gate returning explicit errors rather than synthetic clock guesses.
class null_clock_gate final : public clock_gate
{
public:
    [[nodiscard]] std::int32_t enable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::int32_t disable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::uint32_t peripheral_clock_hz(std::uint32_t token) const noexcept override;
};

/// @brief Cache maintenance and memory barrier seam for DMA coherency.
class dma_cache_ops
{
public:
    virtual void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept = 0;
    virtual void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept = 0;
    virtual void data_memory_barrier() noexcept = 0;
    virtual void data_sync_barrier() noexcept = 0;

    /// Line size this policy will maintain. 1 means a barrier or no-op that cannot
    /// discard a neighbor. 32 means a partial buffer shares a line with other data.
    [[nodiscard]] virtual std::size_t maintenance_line_bytes() const noexcept
    {
        return 1U;
    }

protected:
    ~dma_cache_ops() noexcept = default;
};

/// @brief Barrier-only cache policy for hardware-coherent paths or host simulation.
class null_dma_cache_ops final : public dma_cache_ops
{
public:
    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void data_memory_barrier() noexcept override;
    void data_sync_barrier() noexcept override;
};

/// @brief Monotonic microsecond clock and bounded delay seam.
class monotonic_clock
{
public:
    [[nodiscard]] virtual std::uint64_t now_us() noexcept = 0;
    virtual void delay_us(std::uint32_t us) noexcept = 0;

protected:
    ~monotonic_clock() noexcept = default;
};

/// @brief Fallback clock returning zero (forces bounded poll limits when no timer is injected).
class null_monotonic_clock final : public monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override;
    void delay_us(std::uint32_t us) noexcept override;
};

/// @brief Explicit dependency bundle passed to portable peripheral drivers.
struct environment
{
    mmio_bus* bus{nullptr};
    irq_guard_policy* irq_guard{nullptr};
    irq_controller* irqs{nullptr};
    clock_gate* clocks{nullptr};
    dma_cache_ops* cache{nullptr};
    monotonic_clock* clock{nullptr};
    execution_domain domain{execution_domain::bare_metal};

    [[nodiscard]] bool is_complete() const noexcept;
    [[nodiscard]] bool allows_privileged_cache_ops() const noexcept;
};

/// @brief Poll register bits until `(bus.read32(base, offset) & mask) == expected`.
/// @return `k_ok` on match, `k_io` on bus fault, or `k_timed_out` when @p timeout_us or
///         @p max_polls expires.
[[nodiscard]] std::int32_t wait_register_bits(mmio_bus& bus, std::uintptr_t base,
                                              std::uint32_t offset, std::uint32_t mask,
                                              std::uint32_t expected, monotonic_clock& clock,
                                              std::uint64_t timeout_us,
                                              std::uint32_t max_polls = 1000000U) noexcept;

/// @brief Poll register until `(bus.read32(base, offset) & ready_mask) != 0` or
///        `(val & fault_mask) != 0`, capturing the last status word in @p out_status.
[[nodiscard]] std::int32_t wait_register_any(mmio_bus& bus, std::uintptr_t base,
                                             std::uint32_t offset, std::uint32_t ready_mask,
                                             std::uint32_t fault_mask, monotonic_clock& clock,
                                             std::uint64_t timeout_us, std::uint32_t& out_status,
                                             std::uint32_t max_polls = 1000000U) noexcept;

} // namespace hephaestus::core
