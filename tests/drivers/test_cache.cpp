// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{

constexpr std::uintptr_t k_scb_base = 0xE000ED00U;
constexpr std::uintptr_t k_cache_base = 0xE000EF50U;
constexpr std::uint32_t k_scb_ccr = 0x14U;
constexpr std::uint32_t k_dcimvac_off = 0x0CU; // 0xE000EF5C
constexpr std::uint32_t k_dccmvac_off = 0x18U; // 0xE000EF68
constexpr std::uint32_t k_ccr_dc_bit = 1U << 16U;

TEST(CacheDriverTest, AlignRangeHandlesZeroUnalignedAndOverflow)
{
    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;

    EXPECT_EQ(hephaestus::drivers::align_cache_range(0x1004U, 0U, 32U, start, end),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(start, 0U);
    EXPECT_EQ(end, 0U);

    EXPECT_EQ(hephaestus::drivers::align_cache_range(0x20000013U, 40U, 32U, start, end),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(start, 0x20000000U);
    EXPECT_EQ(end, 0x20000040U);

    EXPECT_EQ(hephaestus::drivers::align_cache_range(0x20000000U, 64U, 0U, start, end),
              hephaestus::hal::error::k_invalid);
    EXPECT_EQ(hephaestus::drivers::align_cache_range(0x20000000U, 64U, 24U, start, end),
              hephaestus::hal::error::k_invalid);

    const std::uintptr_t near_max = std::numeric_limits<std::uintptr_t>::max() - 15U;
    EXPECT_EQ(hephaestus::drivers::align_cache_range(near_max, 32U, 32U, start, end),
              hephaestus::hal::error::k_invalid);
}

TEST(CacheDriverTest, UserspaceDomainRejectedForPrivilegedCacheOps)
{
    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;
    EXPECT_EQ(hephaestus::drivers::validate_privileged_cache_op(
                  hephaestus::core::execution_domain::authorized_userspace, 0x100000U, 64U, 32U,
                  start, end),
              hephaestus::hal::error::k_perm);
    EXPECT_EQ(hephaestus::drivers::validate_privileged_cache_op(
                  hephaestus::core::execution_domain::bare_metal, 0x100000U, 64U, 32U, start, end),
              hephaestus::hal::error::k_ok);
}

TEST(CacheDriverTest, CortexM7DcacheCleanAndInvalidateTrace)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_scb_base, 0x40U, "SCB");
    sim.bus.add_window(k_cache_base, 0x40U, "CACHE");
    sim.bus.poke32(k_scb_base, k_scb_ccr, k_ccr_dc_bit);

    hephaestus::drivers::cortex_m7_dcache_ops ops(sim.bus, sim.cache,
                                                  hephaestus::core::execution_domain::bare_metal,
                                                  k_scb_base, k_cache_base);

    EXPECT_TRUE(ops.is_dcache_enabled());
    ops.clean_for_device(0x24000010U, 48U);
    EXPECT_EQ(ops.last_status(), hephaestus::hal::error::k_invalid);

    ops.clean_for_device(0x24000000U, 64U);
    EXPECT_EQ(ops.last_status(), hephaestus::hal::error::k_ok);

    ops.invalidate_from_device(0x24000100U, 32U);
    EXPECT_EQ(ops.last_status(), hephaestus::hal::error::k_ok);

    const auto trace = sim.bus.trace();
    std::vector<std::uint32_t> cleaned;
    std::vector<std::uint32_t> invalidated;
    for (const auto& rec : trace)
    {
        if (rec.is_write && rec.base == k_cache_base && rec.offset == k_dccmvac_off)
        {
            cleaned.push_back(rec.value);
        }
        if (rec.is_write && rec.base == k_cache_base && rec.offset == k_dcimvac_off)
        {
            invalidated.push_back(rec.value);
        }
    }
    ASSERT_EQ(cleaned.size(), 2U);
    EXPECT_EQ(cleaned[0], 0x24000000U);
    EXPECT_EQ(cleaned[1], 0x24000020U);
    for (const std::uint32_t line : cleaned)
    {
        EXPECT_NE(line, 0x24000010U);
    }
    ASSERT_EQ(invalidated.size(), 1U);
    EXPECT_EQ(invalidated[0], 0x24000100U);
}

TEST(CacheDriverTest, CortexM7DcacheDisabledSkipsMaintenanceWrites)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_scb_base, 0x40U, "SCB");
    sim.bus.add_window(k_cache_base, 0x40U, "CACHE");
    sim.bus.poke32(k_scb_base, k_scb_ccr, 0U);

    hephaestus::drivers::cortex_m7_dcache_ops ops(sim.bus, sim.cache,
                                                  hephaestus::core::execution_domain::rtos_kernel,
                                                  k_scb_base, k_cache_base);

    EXPECT_FALSE(ops.is_dcache_enabled());
    ops.clean_for_device(0x24000000U, 64U);
    EXPECT_EQ(ops.last_status(), hephaestus::hal::error::k_ok);
    for (const auto& rec : sim.bus.trace())
    {
        EXPECT_NE(rec.base, k_cache_base);
    }
    EXPECT_FALSE(sim.cache.ops().empty());
}

TEST(CacheDriverTest, CortexM7UserspaceAndBusFaultErrors)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_scb_base, 0x40U, "SCB");
    sim.bus.add_window(k_cache_base, 0x40U, "CACHE");
    sim.bus.poke32(k_scb_base, k_scb_ccr, k_ccr_dc_bit);

    hephaestus::drivers::cortex_m7_dcache_ops user_ops(
        sim.bus, sim.cache, hephaestus::core::execution_domain::authorized_userspace, k_scb_base,
        k_cache_base);
    user_ops.clean_for_device(0x24000000U, 32U);
    EXPECT_EQ(user_ops.last_status(), hephaestus::hal::error::k_perm);

    hephaestus::drivers::cortex_m7_dcache_ops kernel_ops(
        sim.bus, sim.cache, hephaestus::core::execution_domain::bare_metal, k_scb_base,
        k_cache_base);
    sim.bus.set_force_bus_fault(true);
    kernel_ops.invalidate_from_device(0x24000000U, 32U);
    EXPECT_EQ(kernel_ops.last_status(), hephaestus::hal::error::k_io);
}

TEST(CacheDriverTest, CortexMBarrierOpsSafeNoOverflow)
{
    hephaestus::drivers::cortex_m_barrier_cache_ops m_ops;
    m_ops.clean_for_device(0x20000000U, 64U);
    m_ops.invalidate_from_device(0x20000000U, 64U);
    m_ops.data_memory_barrier();
    m_ops.data_sync_barrier();
    SUCCEED();
}

TEST(CacheDriverTest, OwnedSpanStaysInsideTheCallerBuffer)
{
    constexpr std::uintptr_t k_owner = 0x10000000U;
    constexpr std::size_t k_owner_bytes = 1536U;
    std::uintptr_t addr = 0U;
    std::size_t size = 0U;
    ASSERT_EQ(hephaestus::drivers::owned_maintenance_span(k_owner, k_owner_bytes, k_owner, 60U, 32U,
                                                          addr, size),
              hephaestus::hal::error::k_ok);
    EXPECT_EQ(addr, k_owner);
    EXPECT_EQ(size, 64U);
    EXPECT_LT(addr + size, k_owner + k_owner_bytes + 1U);

    EXPECT_FALSE(hephaestus::drivers::range_owns_cache_lines(k_owner + 4U, 512U, 32U));
    EXPECT_EQ(hephaestus::drivers::owned_maintenance_span(k_owner + 4U, 512U, k_owner + 4U, 512U,
                                                          32U, addr, size),
              hephaestus::hal::error::k_invalid);
}

} // namespace
