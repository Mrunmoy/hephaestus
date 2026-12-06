// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file ring_buffer.hpp
/// @brief Fixed-capacity, zero-allocation single-context and lock-free SPSC ring buffers
///        with explicit overflow drop accounting.

#include "hephaestus/hal/error.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>
#include <utility>

namespace hephaestus::core
{

/// @brief Single-context (or externally serialized) fixed power-of-two FIFO ring buffer.
template <typename ElementType, std::size_t Capacity>
class ring_buffer
{
public:
    using value_type = ElementType;

    static_assert(Capacity > 0U, "Capacity must be non-zero");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "Capacity must be a power of two");

    static constexpr std::size_t k_capacity = Capacity;
    static constexpr std::size_t k_mask = Capacity - 1U;

    ring_buffer() noexcept = default;

    ~ring_buffer() noexcept(std::is_nothrow_destructible_v<ElementType>)
    {
        clear();
    }

    ring_buffer(const ring_buffer&) = delete;
    ring_buffer& operator=(const ring_buffer&) = delete;
    ring_buffer(ring_buffer&&) = delete;
    ring_buffer& operator=(ring_buffer&&) = delete;

    [[nodiscard]] std::size_t size() const noexcept
    {
        return m_count;
    }

    [[nodiscard]] static constexpr std::size_t capacity() noexcept
    {
        return k_capacity;
    }

    [[nodiscard]] bool empty() const noexcept
    {
        return m_count == 0U;
    }

    [[nodiscard]] bool full() const noexcept
    {
        return m_count == k_capacity;
    }

    [[nodiscard]] std::uint32_t dropped_count() const noexcept
    {
        return m_dropped;
    }

    void reset_dropped_count() noexcept
    {
        m_dropped = 0U;
    }

    [[nodiscard]] std::int32_t
    push(const ElementType& value) noexcept(std::is_nothrow_copy_constructible_v<ElementType>)
    {
        if (m_count == k_capacity)
        {
            ++m_dropped;
            return ::hephaestus::hal::error::k_no_mem;
        }
        ::new (raw_slot(m_head)) ElementType(value);
        m_head = (m_head + 1U) & k_mask;
        ++m_count;
        return ::hephaestus::hal::error::k_ok;
    }

    [[nodiscard]] std::int32_t
    push(ElementType&& value) noexcept(std::is_nothrow_move_constructible_v<ElementType>)
    {
        if (m_count == k_capacity)
        {
            ++m_dropped;
            return ::hephaestus::hal::error::k_no_mem;
        }
        ::new (raw_slot(m_head)) ElementType(std::move(value));
        m_head = (m_head + 1U) & k_mask;
        ++m_count;
        return ::hephaestus::hal::error::k_ok;
    }

    [[nodiscard]] bool
    pop(ElementType& out) noexcept(std::is_nothrow_move_assignable_v<ElementType> &&
                                   std::is_nothrow_destructible_v<ElementType>)
    {
        if (m_count == 0U)
        {
            return false;
        }
        ElementType* slot = slot_ptr(m_tail);
        out = std::move(*slot);
        slot->~ElementType();
        m_tail = (m_tail + 1U) & k_mask;
        --m_count;
        return true;
    }

    void clear() noexcept(std::is_nothrow_destructible_v<ElementType>)
    {
        while (m_count > 0U)
        {
            slot_ptr(m_tail)->~ElementType();
            m_tail = (m_tail + 1U) & k_mask;
            --m_count;
        }
        m_head = 0U;
        m_tail = 0U;
    }

private:
    struct alignas(ElementType) storage_slot
    {
        unsigned char bytes[sizeof(ElementType)];
    };

    void* raw_slot(std::size_t idx) noexcept
    {
        return static_cast<void*>(m_storage[idx].bytes);
    }

    ElementType* slot_ptr(std::size_t idx) noexcept
    {
        return std::launder(reinterpret_cast<ElementType*>(m_storage[idx].bytes));
    }

    storage_slot m_storage[k_capacity]{};
    std::size_t m_head{0U};
    std::size_t m_tail{0U};
    std::size_t m_count{0U};
    std::uint32_t m_dropped{0U};
};

/// @brief Wait-free single-producer single-consumer ring buffer for ISR-producer / thread-consumer
///        paths using 32-bit acquire/release atomics (no libatomic required on ARMv7-M/A).
template <typename ElementType, std::size_t Capacity>
class spsc_ring_buffer
{
public:
    static_assert(Capacity > 0U, "Capacity must be non-zero");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "Capacity must be a power of two");
    static_assert(Capacity <= 0x40000000U, "Capacity must fit in 32-bit unsigned difference");
    static_assert(std::is_trivially_copyable_v<ElementType>,
                  "spsc_ring_buffer requires trivially copyable elements for lock-free transfer");

    static constexpr std::uint32_t k_capacity = static_cast<std::uint32_t>(Capacity);
    static constexpr std::uint32_t k_mask = k_capacity - 1U;

    spsc_ring_buffer() noexcept = default;

    spsc_ring_buffer(const spsc_ring_buffer&) = delete;
    spsc_ring_buffer& operator=(const spsc_ring_buffer&) = delete;
    spsc_ring_buffer(spsc_ring_buffer&&) = delete;
    spsc_ring_buffer& operator=(spsc_ring_buffer&&) = delete;

    /// @brief Producer-only push. Safe concurrently with one consumer calling pop().
    [[nodiscard]] bool try_push(const ElementType& value) noexcept
    {
        const std::uint32_t head = m_head.load(std::memory_order_relaxed);
        const std::uint32_t tail = m_tail.load(std::memory_order_acquire);
        if (static_cast<std::uint32_t>(head - tail) >= k_capacity)
        {
            m_dropped.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }
        m_storage[head & k_mask] = value;
        m_head.store(head + 1U, std::memory_order_release);
        return true;
    }

    /// @brief Consumer-only pop. Safe concurrently with one producer calling try_push().
    [[nodiscard]] bool try_pop(ElementType& out) noexcept
    {
        const std::uint32_t tail = m_tail.load(std::memory_order_relaxed);
        const std::uint32_t head = m_head.load(std::memory_order_acquire);
        if (head == tail)
        {
            return false;
        }
        out = m_storage[tail & k_mask];
        m_tail.store(tail + 1U, std::memory_order_release);
        return true;
    }

    /// @brief Approximate queued count (exact when called from producer or consumer side).
    [[nodiscard]] std::uint32_t size() const noexcept
    {
        const std::uint32_t head = m_head.load(std::memory_order_acquire);
        const std::uint32_t tail = m_tail.load(std::memory_order_acquire);
        return static_cast<std::uint32_t>(head - tail);
    }

    [[nodiscard]] bool empty() const noexcept
    {
        return size() == 0U;
    }

    [[nodiscard]] bool full() const noexcept
    {
        return size() >= k_capacity;
    }

    [[nodiscard]] std::uint32_t dropped_count() const noexcept
    {
        return m_dropped.load(std::memory_order_relaxed);
    }

    void reset() noexcept
    {
        m_head.store(0U, std::memory_order_release);
        m_tail.store(0U, std::memory_order_release);
        m_dropped.store(0U, std::memory_order_release);
    }

private:
    std::array<ElementType, Capacity> m_storage{};
    std::atomic<std::uint32_t> m_head{0U};
    std::atomic<std::uint32_t> m_tail{0U};
    std::atomic<std::uint32_t> m_dropped{0U};
};

} // namespace hephaestus::core
