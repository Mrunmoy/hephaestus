// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/platform_env.hpp"

#include "hephaestus/hal/time_span.hpp"

#include <atomic>

namespace hephaestus::core
{

// ── null policies ────────────────────────────────────────────
std::uint32_t null_irq_guard::lock() noexcept
{
    return 0U;
}

void null_irq_guard::unlock(std::uint32_t /*state*/) noexcept {}

void null_irq_controller::enable_line(std::uint32_t /*irq*/, std::uint8_t /*priority*/) noexcept {}

void null_irq_controller::disable_line(std::uint32_t /*irq*/) noexcept {}

std::int32_t null_clock_gate::enable_peripheral(std::uint32_t /*token*/) noexcept
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t null_clock_gate::disable_peripheral(std::uint32_t /*token*/) noexcept
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::uint32_t null_clock_gate::peripheral_clock_hz(std::uint32_t /*token*/) const noexcept
{
    return 0U;
}

void null_dma_cache_ops::clean_for_device(std::uintptr_t /*addr*/, std::size_t /*size*/) noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

void null_dma_cache_ops::invalidate_from_device(std::uintptr_t /*addr*/,
                                                std::size_t /*size*/) noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

void null_dma_cache_ops::data_memory_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

void null_dma_cache_ops::data_sync_barrier() noexcept
{
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

std::uint64_t null_monotonic_clock::now_us() noexcept
{
    return 0U;
}

void null_monotonic_clock::delay_us(std::uint32_t /*us*/) noexcept {}

// ── environment ──────────────────────────────────────────────
bool environment::is_complete() const noexcept
{
    return bus != nullptr && irq_guard != nullptr && irqs != nullptr && clocks != nullptr &&
           cache != nullptr && clock != nullptr;
}

bool environment::allows_privileged_cache_ops() const noexcept
{
    return domain != execution_domain::authorized_userspace;
}

// ── bounded polling ──────────────────────────────────────────
std::int32_t wait_register_bits(mmio_bus& bus, std::uintptr_t base, std::uint32_t offset,
                                std::uint32_t mask, std::uint32_t expected, monotonic_clock& clock,
                                std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    if (mask == 0U || max_polls == 0U)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const std::uint64_t start_us = clock.now_us();
    for (std::uint32_t poll = 0U; poll < max_polls; ++poll)
    {
        const std::uint32_t val = bus.read32(base, offset);
        if (bus.had_bus_fault())
        {
            return ::hephaestus::hal::error::k_io;
        }
        if ((val & mask) == (expected & mask))
        {
            return ::hephaestus::hal::error::k_ok;
        }
        const std::uint64_t now = clock.now_us();
        if (::hephaestus::hal::elapsed_us(start_us, now) >= timeout_us)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
    }
    return ::hephaestus::hal::error::k_timed_out;
}

std::int32_t wait_register_any(mmio_bus& bus, std::uintptr_t base, std::uint32_t offset,
                               std::uint32_t ready_mask, std::uint32_t fault_mask,
                               monotonic_clock& clock, std::uint64_t timeout_us,
                               std::uint32_t& out_status, std::uint32_t max_polls) noexcept
{
    if ((ready_mask == 0U && fault_mask == 0U) || max_polls == 0U)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const std::uint64_t start_us = clock.now_us();
    for (std::uint32_t poll = 0U; poll < max_polls; ++poll)
    {
        const std::uint32_t val = bus.read32(base, offset);
        out_status = val;
        if (bus.had_bus_fault())
        {
            return ::hephaestus::hal::error::k_io;
        }
        if ((val & fault_mask) != 0U)
        {
            return ::hephaestus::hal::error::k_io;
        }
        if ((val & ready_mask) != 0U)
        {
            return ::hephaestus::hal::error::k_ok;
        }
        const std::uint64_t now = clock.now_us();
        if (::hephaestus::hal::elapsed_us(start_us, now) >= timeout_us)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
    }
    return ::hephaestus::hal::error::k_timed_out;
}

} // namespace hephaestus::core
