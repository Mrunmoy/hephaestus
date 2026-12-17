// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sim_env.hpp
/// @brief Reusable simulated platform environment (clock, IRQ guard/controller,
///        clock gate, DMA cache tracker) for production-code driver testing.

#include "hephaestus/core/platform_env.hpp"
#include "sim_mmio_bus.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace hephaestus::sim
{

/// @brief Deterministic simulated monotonic clock with auto-step on poll.
class sim_clock final : public ::hephaestus::core::monotonic_clock
{
public:
    explicit sim_clock(std::uint64_t step_per_query_us = 1U) noexcept;

    [[nodiscard]] std::uint64_t now_us() noexcept override;
    void delay_us(std::uint32_t us) noexcept override;

    void advance_us(std::uint64_t us) noexcept;
    void set_step_per_query(std::uint64_t us) noexcept;
    [[nodiscard]] std::uint64_t current_us() const noexcept;
    [[nodiscard]] std::uint64_t total_delay_us() const noexcept;

private:
    std::atomic<std::uint64_t> m_now_us{0U};
    std::atomic<std::uint64_t> m_step_us{1U};
    std::atomic<std::uint64_t> m_delayed_us{0U};
};

/// @brief Host mutex-backed critical section testing thread safety and nesting invariants.
class sim_irq_guard final : public ::hephaestus::core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override;
    void unlock(std::uint32_t state) noexcept override;

    [[nodiscard]] std::size_t lock_count() const noexcept;
    [[nodiscard]] std::size_t unlock_count() const noexcept;
    [[nodiscard]] std::size_t imbalanced_count() const noexcept;
    [[nodiscard]] bool held() const noexcept;

private:
    std::mutex m_mutex;
    std::atomic<std::size_t> m_locks{0U};
    std::atomic<std::size_t> m_unlocks{0U};
    std::atomic<std::size_t> m_imbalanced{0U};
    std::atomic<bool> m_held{false};
};

/// @brief Recorded IRQ enable/disable calls for line-arming verification.
class sim_irq_controller final : public ::hephaestus::core::irq_controller
{
public:
    struct irq_record
    {
        bool enabled{false};
        std::uint8_t priority{0U};
        std::size_t enable_count{0U};
        std::size_t disable_count{0U};
    };

    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override;
    void disable_line(std::uint32_t irq) noexcept override;

    [[nodiscard]] bool is_enabled(std::uint32_t irq) const;
    [[nodiscard]] irq_record record(std::uint32_t irq) const;
    void reset();

private:
    mutable std::mutex m_mutex;
    std::unordered_map<std::uint32_t, irq_record> m_lines;
};

/// @brief Clock-gate simulator enforcing clock enable refcounts and injected PCLK failures.
class sim_clock_gate final : public ::hephaestus::core::clock_gate
{
public:
    void set_clock_hz(std::uint32_t token, std::uint32_t hz);
    void set_default_clock_hz(std::uint32_t hz);
    void inject_enable_error(std::uint32_t token, std::int32_t err);

    [[nodiscard]] std::int32_t enable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::int32_t disable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::uint32_t peripheral_clock_hz(std::uint32_t token) const noexcept override;

    [[nodiscard]] bool is_enabled(std::uint32_t token) const;
    [[nodiscard]] std::size_t enable_count(std::uint32_t token) const;
    void reset();

private:
    mutable std::mutex m_mutex;
    std::uint32_t m_default_hz{100000000U};
    std::unordered_map<std::uint32_t, std::uint32_t> m_freq_hz;
    std::unordered_map<std::uint32_t, std::int32_t> m_injected_errors;
    std::unordered_map<std::uint32_t, std::size_t> m_refcounts;
    std::unordered_map<std::uint32_t, std::size_t> m_enable_calls;
};

/// @brief DMA cache-maintenance and barrier verifier tracking ranges & alignment.
class sim_dma_cache_ops final : public ::hephaestus::core::dma_cache_ops
{
public:
    struct cache_op
    {
        enum class kind : std::uint8_t
        {
            clean,
            invalidate,
            dmb,
            dsb
        };

        kind type{kind::clean};
        std::uintptr_t addr{0U};
        std::size_t size{0U};
    };

    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void data_memory_barrier() noexcept override;
    void data_sync_barrier() noexcept override;
    [[nodiscard]] std::size_t maintenance_line_bytes() const noexcept override;

    void set_maintenance_line_bytes(std::size_t line_bytes) noexcept;

    [[nodiscard]] std::vector<cache_op> ops() const;
    void clear();

private:
    mutable std::mutex m_mutex;
    std::vector<cache_op> m_ops;
    std::size_t m_line_bytes{1U};
};

/// @brief Complete simulated environment bundle wired directly into Hephaestus drivers.
struct sim_environment
{
    sim_mmio_bus bus;
    sim_irq_guard irq_guard;
    sim_irq_controller irqs;
    sim_clock_gate clocks;
    sim_dma_cache_ops cache;
    sim_clock clock;

    [[nodiscard]] ::hephaestus::core::environment
    as_env(::hephaestus::core::execution_domain domain =
               ::hephaestus::core::execution_domain::bare_metal) noexcept;
};

} // namespace hephaestus::sim
