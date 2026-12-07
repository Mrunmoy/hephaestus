// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Privileged Cortex-A9 D-cache maintenance by VA (PoC), delegating alignment/overflow checks
// to the portable Hephaestus cache validation policy.

#include "hephaestus/hal/cache_a9.hpp"

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/cache.hpp"

namespace hephaestus
{
namespace hal
{

void cache_clean_data(std::uint32_t addr, std::uint32_t size)
{
    constexpr std::size_t k_line_bytes = 32U;
    // DCCMVAC writes the whole line. Refuse a range that shares that line with other data
    // instead of rounding outward.
    if (!drivers::range_owns_cache_lines(addr, size, k_line_bytes))
    {
        return;
    }
    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;
    if (drivers::validate_privileged_cache_op(core::execution_domain::bare_metal, addr, size,
                                              k_line_bytes, start, end) != error::k_ok ||
        size == 0U)
    {
        return;
    }

    for (std::uintptr_t a = start; a < end; a += k_line_bytes)
    {
        const std::uint32_t va = static_cast<std::uint32_t>(a);
        __asm volatile("mcr p15, 0, %0, c7, c10, 1" ::"r"(va) : "memory"); // DCCMVAC
    }
    __asm volatile("dsb" ::: "memory");
}

void cache_invalidate_data(std::uint32_t addr, std::uint32_t size)
{
    constexpr std::size_t k_line_bytes = 32U;
    if (!drivers::range_owns_cache_lines(addr, size, k_line_bytes))
    {
        return;
    }
    std::uintptr_t start = 0U;
    std::uintptr_t end = 0U;
    if (drivers::validate_privileged_cache_op(core::execution_domain::bare_metal, addr, size,
                                              k_line_bytes, start, end) != error::k_ok ||
        size == 0U)
    {
        return;
    }

    for (std::uintptr_t a = start; a < end; a += k_line_bytes)
    {
        const std::uint32_t va = static_cast<std::uint32_t>(a);
        __asm volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(va) : "memory"); // DCIMVAC
    }
    __asm volatile("dsb" ::: "memory");
}

} // namespace hal
} // namespace hephaestus
