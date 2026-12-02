// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Privileged A9 D-cache by-VA maintenance. Same sequence previously inlined
// in gem.cpp (32 B lines, DCCMVAC / DCIMVAC, DSB).

#include "hephaestus/hal/cache_a9.hpp"

namespace hephaestus
{
namespace hal
{
void cache_clean_data(std::uint32_t addr, std::uint32_t size)
{
    const std::uint32_t line = 32u;
    const std::uint32_t start = addr & ~(line - 1u);
    const std::uint32_t end = addr + size;
    for (std::uint32_t a = start; a < end; a += line)
    {
        __asm volatile("mcr p15, 0, %0, c7, c10, 1" ::"r"(a) : "memory"); // DCCMVAC
    }
    __asm volatile("dsb" ::: "memory");
}

void cache_invalidate_data(std::uint32_t addr, std::uint32_t size)
{
    const std::uint32_t line = 32u;
    const std::uint32_t start = addr & ~(line - 1u);
    const std::uint32_t end = addr + size;
    for (std::uint32_t a = start; a < end; a += line)
    {
        __asm volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(a) : "memory"); // DCIMVAC
    }
    __asm volatile("dsb" ::: "memory");
}
} // namespace hal
} // namespace hephaestus
