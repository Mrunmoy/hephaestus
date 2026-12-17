// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "sim_env.hpp"

namespace hephaestus::sim
{

// ── sim_clock ────────────────────────────────────────────────
sim_clock::sim_clock(std::uint64_t step_per_query_us) noexcept
    : m_step_us(step_per_query_us)
{
}

std::uint64_t sim_clock::now_us() noexcept
{
    const std::uint64_t step = m_step_us.load(std::memory_order_relaxed);
    return m_now_us.fetch_add(step, std::memory_order_relaxed);
}

void sim_clock::delay_us(std::uint32_t us) noexcept
{
    m_now_us.fetch_add(us, std::memory_order_relaxed);
    m_delayed_us.fetch_add(us, std::memory_order_relaxed);
}

void sim_clock::advance_us(std::uint64_t us) noexcept
{
    m_now_us.fetch_add(us, std::memory_order_relaxed);
}

void sim_clock::set_step_per_query(std::uint64_t us) noexcept
{
    m_step_us.store(us, std::memory_order_relaxed);
}

std::uint64_t sim_clock::current_us() const noexcept
{
    return m_now_us.load(std::memory_order_relaxed);
}

std::uint64_t sim_clock::total_delay_us() const noexcept
{
    return m_delayed_us.load(std::memory_order_relaxed);
}

// ── sim_irq_guard ────────────────────────────────────────────
std::uint32_t sim_irq_guard::lock() noexcept
{
    m_mutex.lock();
    m_held.store(true, std::memory_order_relaxed);
    m_locks.fetch_add(1U, std::memory_order_relaxed);
    return 0xA55A0001U;
}

void sim_irq_guard::unlock(std::uint32_t state) noexcept
{
    if (state != 0xA55A0001U || !m_held.load(std::memory_order_relaxed))
    {
        m_imbalanced.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    m_held.store(false, std::memory_order_relaxed);
    m_unlocks.fetch_add(1U, std::memory_order_relaxed);
    m_mutex.unlock();
}

std::size_t sim_irq_guard::lock_count() const noexcept
{
    return m_locks.load(std::memory_order_relaxed);
}

std::size_t sim_irq_guard::unlock_count() const noexcept
{
    return m_unlocks.load(std::memory_order_relaxed);
}

bool sim_irq_guard::held() const noexcept
{
    return m_held.load(std::memory_order_relaxed);
}

std::size_t sim_irq_guard::imbalanced_count() const noexcept
{
    return m_imbalanced.load(std::memory_order_relaxed);
}

// ── sim_irq_controller ───────────────────────────────────────
void sim_irq_controller::enable_line(std::uint32_t irq, std::uint8_t priority) noexcept
{
    const std::scoped_lock lock(m_mutex);
    irq_record& rec = m_lines[irq];
    rec.enabled = true;
    rec.priority = priority;
    ++rec.enable_count;
}

void sim_irq_controller::disable_line(std::uint32_t irq) noexcept
{
    const std::scoped_lock lock(m_mutex);
    irq_record& rec = m_lines[irq];
    rec.enabled = false;
    ++rec.disable_count;
}

bool sim_irq_controller::is_enabled(std::uint32_t irq) const
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_lines.find(irq);
    return it != m_lines.end() && it->second.enabled;
}

sim_irq_controller::irq_record sim_irq_controller::record(std::uint32_t irq) const
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_lines.find(irq);
    if (it == m_lines.end())
    {
        return irq_record{};
    }
    return it->second;
}

void sim_irq_controller::reset()
{
    const std::scoped_lock lock(m_mutex);
    m_lines.clear();
}

// ── sim_clock_gate ───────────────────────────────────────────
void sim_clock_gate::set_clock_hz(std::uint32_t token, std::uint32_t hz)
{
    const std::scoped_lock lock(m_mutex);
    m_freq_hz[token] = hz;
}

void sim_clock_gate::set_default_clock_hz(std::uint32_t hz)
{
    const std::scoped_lock lock(m_mutex);
    m_default_hz = hz;
}

void sim_clock_gate::inject_enable_error(std::uint32_t token, std::int32_t err)
{
    const std::scoped_lock lock(m_mutex);
    m_injected_errors[token] = err;
}

std::int32_t sim_clock_gate::enable_peripheral(std::uint32_t token) noexcept
{
    const std::scoped_lock lock(m_mutex);
    const auto err_it = m_injected_errors.find(token);
    if (err_it != m_injected_errors.end() && err_it->second != ::hephaestus::hal::error::k_ok)
    {
        return err_it->second;
    }
    ++m_refcounts[token];
    ++m_enable_calls[token];
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t sim_clock_gate::disable_peripheral(std::uint32_t token) noexcept
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_refcounts.find(token);
    if (it == m_refcounts.end() || it->second == 0U)
    {
        return ::hephaestus::hal::error::k_no_entry;
    }
    --it->second;
    return ::hephaestus::hal::error::k_ok;
}

std::uint32_t sim_clock_gate::peripheral_clock_hz(std::uint32_t token) const noexcept
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_freq_hz.find(token);
    if (it != m_freq_hz.end())
    {
        return it->second;
    }
    return m_default_hz;
}

bool sim_clock_gate::is_enabled(std::uint32_t token) const
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_refcounts.find(token);
    return it != m_refcounts.end() && it->second > 0U;
}

std::size_t sim_clock_gate::enable_count(std::uint32_t token) const
{
    const std::scoped_lock lock(m_mutex);
    const auto it = m_enable_calls.find(token);
    return it != m_enable_calls.end() ? it->second : 0U;
}

void sim_clock_gate::reset()
{
    const std::scoped_lock lock(m_mutex);
    m_freq_hz.clear();
    m_injected_errors.clear();
    m_refcounts.clear();
    m_enable_calls.clear();
}

// ── sim_dma_cache_ops ────────────────────────────────────────
void sim_dma_cache_ops::clean_for_device(std::uintptr_t addr, std::size_t size) noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const std::scoped_lock lock(m_mutex);
    m_ops.push_back(cache_op{cache_op::kind::clean, addr, size});
}

void sim_dma_cache_ops::invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const std::scoped_lock lock(m_mutex);
    m_ops.push_back(cache_op{cache_op::kind::invalidate, addr, size});
}

void sim_dma_cache_ops::data_memory_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const std::scoped_lock lock(m_mutex);
    m_ops.push_back(cache_op{cache_op::kind::dmb, 0U, 0U});
}

void sim_dma_cache_ops::data_sync_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const std::scoped_lock lock(m_mutex);
    m_ops.push_back(cache_op{cache_op::kind::dsb, 0U, 0U});
}

std::size_t sim_dma_cache_ops::maintenance_line_bytes() const noexcept
{
    return m_line_bytes;
}

void sim_dma_cache_ops::set_maintenance_line_bytes(std::size_t line_bytes) noexcept
{
    m_line_bytes = line_bytes == 0U ? 1U : line_bytes;
}

std::vector<sim_dma_cache_ops::cache_op> sim_dma_cache_ops::ops() const
{
    const std::scoped_lock lock(m_mutex);
    return m_ops;
}

void sim_dma_cache_ops::clear()
{
    const std::scoped_lock lock(m_mutex);
    m_ops.clear();
}

// ── sim_environment ──────────────────────────────────────────
::hephaestus::core::environment
sim_environment::as_env(::hephaestus::core::execution_domain domain) noexcept
{
    ::hephaestus::core::environment env{};
    env.bus = &bus;
    env.irq_guard = &irq_guard;
    env.irqs = &irqs;
    env.clocks = &clocks;
    env.cache = &cache;
    env.clock = &clock;
    env.domain = domain;
    return env;
}

} // namespace hephaestus::sim
