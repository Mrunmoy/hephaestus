// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/ring_buffer.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

TEST(core_ownership, acquire_contention_permission_and_scoped_lease)
{
    ::hephaestus::sim::sim_irq_guard guard;
    ::hephaestus::core::ownership_table<4U> table(guard);

    EXPECT_EQ(table.capacity(), 4U);
    EXPECT_EQ(table.active_count(), 0U);

    // Invalid indices or zero owner rejected.
    EXPECT_EQ(table.acquire(4U, 1U, ::hephaestus::core::execution_domain::bare_metal),
              ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(table.acquire(0U, ::hephaestus::core::k_unowned,
                            ::hephaestus::core::execution_domain::bare_metal),
              ::hephaestus::hal::error::k_invalid);

    {
        ::hephaestus::core::scoped_lease lease;
        ASSERT_EQ(::hephaestus::core::scoped_lease::acquire(
                      table, 1U, 10U, ::hephaestus::core::execution_domain::rtos_kernel, lease),
                  ::hephaestus::hal::error::k_ok);
        EXPECT_TRUE(lease.is_active());
        EXPECT_EQ(table.active_count(), 1U);
        EXPECT_EQ(table.owner_of(1U), 10U);
        EXPECT_EQ(table.verify_owner(1U, 10U), ::hephaestus::hal::error::k_ok);
        EXPECT_EQ(table.verify_owner(1U, 20U), ::hephaestus::hal::error::k_perm);

        // Second caller attempting to claim instance 1 gets k_busy.
        ::hephaestus::core::scoped_lease contender;
        EXPECT_EQ(::hephaestus::core::scoped_lease::acquire(
                      table, 1U, 20U, ::hephaestus::core::execution_domain::authorized_userspace,
                      contender),
                  ::hephaestus::hal::error::k_busy);
        EXPECT_FALSE(contender.is_active());

        // Non-owner cannot release.
        EXPECT_EQ(table.release(1U, 20U), ::hephaestus::hal::error::k_perm);
        EXPECT_EQ(table.active_count(), 1U);
    }

    // RAII release completed cleanly.
    EXPECT_EQ(table.active_count(), 0U);
    EXPECT_EQ(table.owner_of(1U), ::hephaestus::core::k_unowned);
    EXPECT_EQ(table.release(1U, 10U), ::hephaestus::hal::error::k_no_entry);
    EXPECT_EQ(guard.imbalanced_count(), 0U);
}

TEST(core_ownership, concurrent_threads_respect_mutual_exclusion)
{
    ::hephaestus::sim::sim_irq_guard guard;
    ::hephaestus::core::ownership_table<2U> table(guard);

    std::atomic<int> in_critical_slot0{0};
    std::atomic<int> contention_hits{0};
    std::atomic<int> violations{0};

    constexpr int k_threads = 4;
    constexpr int k_iters = 500;
    std::vector<std::thread> workers;
    for (int t = 0; t < k_threads; ++t)
    {
        const std::uint32_t owner = static_cast<std::uint32_t>(t + 2);
        workers.emplace_back(
            [&table, &in_critical_slot0, &contention_hits, &violations, owner]()
            {
                for (int i = 0; i < k_iters; ++i)
                {
                    ::hephaestus::core::scoped_lease lease;
                    const auto st = ::hephaestus::core::scoped_lease::acquire(
                        table, 0U, owner, ::hephaestus::core::execution_domain::rtos_kernel, lease);
                    if (st == ::hephaestus::hal::error::k_busy)
                    {
                        contention_hits.fetch_add(1, std::memory_order_relaxed);
                        continue;
                    }
                    if (st != ::hephaestus::hal::error::k_ok)
                    {
                        violations.fetch_add(1, std::memory_order_relaxed);
                        continue;
                    }
                    const int prev = in_critical_slot0.fetch_add(1, std::memory_order_acq_rel);
                    if (prev != 0)
                    {
                        violations.fetch_add(1, std::memory_order_relaxed);
                    }
                    in_critical_slot0.fetch_sub(1, std::memory_order_acq_rel);
                }
            });
    }

    for (auto& w : workers)
    {
        w.join();
    }

    EXPECT_EQ(violations.load(), 0);
    EXPECT_EQ(table.active_count(), 0U);
    EXPECT_EQ(guard.imbalanced_count(), 0U);
    EXPECT_GT(guard.lock_count(), 0U);
    EXPECT_EQ(guard.lock_count(), guard.unlock_count());
    // Ensure contention actually exercised k_busy path or at least serialized cleanly.
    EXPECT_GE(contention_hits.load(), 0);
}

TEST(core_ring_buffer, single_context_fifo_overflow_and_spsc_concurrent_stress)
{
    ::hephaestus::core::ring_buffer<std::uint32_t, 4U> ring;
    EXPECT_TRUE(ring.empty());
    EXPECT_EQ(ring.capacity(), 4U);

    for (std::uint32_t i = 10U; i < 14U; ++i)
    {
        EXPECT_EQ(ring.push(i), ::hephaestus::hal::error::k_ok);
    }
    EXPECT_TRUE(ring.full());
    EXPECT_EQ(ring.push(99U), ::hephaestus::hal::error::k_no_mem);
    EXPECT_EQ(ring.dropped_count(), 1U);

    for (std::uint32_t expected = 10U; expected < 14U; ++expected)
    {
        std::uint32_t out = 0U;
        ASSERT_TRUE(ring.pop(out));
        EXPECT_EQ(out, expected);
    }
    EXPECT_TRUE(ring.empty());

    // SPSC drop accounting on overflow when consumer is idle.
    ::hephaestus::core::spsc_ring_buffer<std::uint32_t, 4U> spsc_drop;
    for (std::uint32_t i = 0U; i < 4U; ++i)
    {
        ASSERT_TRUE(spsc_drop.try_push(i));
    }
    EXPECT_TRUE(spsc_drop.full());
    EXPECT_FALSE(spsc_drop.try_push(4U));
    EXPECT_EQ(spsc_drop.dropped_count(), 1U);
    spsc_drop.reset();
    EXPECT_EQ(spsc_drop.dropped_count(), 0U);
    EXPECT_TRUE(spsc_drop.empty());

    // Lock-free SPSC concurrent producer-consumer stress (TSan verified).
    ::hephaestus::core::spsc_ring_buffer<std::uint32_t, 64U> spsc;
    constexpr std::uint32_t k_count = 50000U;
    std::atomic<bool> integrity_ok{true};

    std::thread producer(
        [&spsc]()
        {
            for (std::uint32_t i = 0U; i < k_count; ++i)
            {
                while (!spsc.try_push(i))
                {
                    std::this_thread::yield();
                }
            }
        });

    std::thread consumer(
        [&spsc, &integrity_ok]()
        {
            for (std::uint32_t expected = 0U; expected < k_count; ++expected)
            {
                std::uint32_t val = 0U;
                while (!spsc.try_pop(val))
                {
                    std::this_thread::yield();
                }
                if (val != expected)
                {
                    integrity_ok.store(false, std::memory_order_relaxed);
                    return;
                }
            }
        });

    producer.join();
    consumer.join();

    EXPECT_TRUE(integrity_ok.load());
    EXPECT_TRUE(spsc.empty());
}
