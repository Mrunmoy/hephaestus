// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file stm32f746_memory.hpp
/// @brief STM32F74xxG memory topology: which bus masters reach which memory, and which memory the
///        Cortex-M7 L1 D-cache covers under the default memory map (RM0385 §2.1, §2.2.1-§2.2.2;
///        AN4667 §1.3; AN4839 §3; PM0253 §2.3.2).
///
/// The F7 topology is not the H743 topology: there is no AXI SRAM or D2/D3 domain. DTCM is
/// reachable by every DMA master through the Cortex-M7 AHBS port and is never cached. ITCM RAM is
/// not on AHBS and no DMA can reach it. SRAM1 and SRAM2 are cacheable (write-back,
/// write-allocate) under the default memory map, so DMA buffers there need clean/invalidate on
/// 32-byte lines. An application MPU region can change cacheability. These helpers describe the
/// default map only; a caller that programs the MPU must account for its own attributes.

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Bus masters that can move data on an STM32F74x (RM0385 Figure 1, §2.1.1-§2.1.13).
enum class stm32f7_bus_master : std::uint8_t
{
    cpu = 0U,
    dma1 = 1U,
    dma2 = 2U,
    eth_dma = 3U,
    otg_hs_dma = 4U,
    dma2d = 5U,
    ltdc = 6U
};

/// @brief Bit set of @ref stm32f7_bus_master values.
[[nodiscard]] constexpr std::uint8_t stm32f7_master_bit(stm32f7_bus_master m) noexcept
{
    return static_cast<std::uint8_t>(1U << static_cast<std::uint8_t>(m));
}

inline constexpr std::uint8_t k_stm32f7_all_dma_masters =
    stm32f7_master_bit(stm32f7_bus_master::dma1) | stm32f7_master_bit(stm32f7_bus_master::dma2) |
    stm32f7_master_bit(stm32f7_bus_master::eth_dma) |
    stm32f7_master_bit(stm32f7_bus_master::otg_hs_dma) |
    stm32f7_master_bit(stm32f7_bus_master::dma2d) | stm32f7_master_bit(stm32f7_bus_master::ltdc);

inline constexpr std::uint8_t k_stm32f7_all_masters = static_cast<std::uint8_t>(
    k_stm32f7_all_dma_masters | stm32f7_master_bit(stm32f7_bus_master::cpu));

/// @brief Kind of memory a region holds.
enum class stm32f7_memory_kind : std::uint8_t
{
    tcm_ram = 0U,
    sram = 1U,
    flash = 2U,
    backup_sram = 3U
};

/// @brief One contiguous memory region of the default memory map.
struct stm32f7_memory_region
{
    const char* name{nullptr};
    std::uintptr_t base{0U};
    std::size_t size{0U};
    stm32f7_memory_kind kind{stm32f7_memory_kind::sram};
    /// Masters that can read the region.
    std::uint8_t read_masters{0U};
    /// Masters that can write the region (flash is written only by the flash interface).
    std::uint8_t write_masters{0U};
    /// L1 D-cache covers the region under the default memory map (PM0253 Table 13).
    bool dcache_default{false};
};

inline constexpr std::size_t k_stm32f7_dcache_line_bytes = 32U;
inline constexpr std::size_t k_stm32f746_region_count = 7U;

/// @brief STM32F746xG regions (RM0385 Figure 2 memory map, 1 MB flash, 320 KB RAM).
/// Backup SRAM sits on AHB1 behind the bus matrix; DMA1 cannot address AHB1 (AN4667 §2.1.7).
inline constexpr std::array<stm32f7_memory_region, k_stm32f746_region_count>
    k_stm32f746_memory_regions{{
        {"itcm_ram", 0x00000000U, 16U * 1024U, stm32f7_memory_kind::tcm_ram,
         stm32f7_master_bit(stm32f7_bus_master::cpu), stm32f7_master_bit(stm32f7_bus_master::cpu),
         false},
        // DMA reads of flash at ITCM addresses are forced through AHB (RM0385 §2.1.6).
        {"flash_itcm", 0x00200000U, 1024U * 1024U, stm32f7_memory_kind::flash,
         k_stm32f7_all_masters, 0U, false},
        {"flash_axim", 0x08000000U, 1024U * 1024U, stm32f7_memory_kind::flash,
         k_stm32f7_all_masters, 0U, true},
        {"dtcm_ram", 0x20000000U, 64U * 1024U, stm32f7_memory_kind::tcm_ram, k_stm32f7_all_masters,
         k_stm32f7_all_masters, false},
        {"sram1", 0x20010000U, 240U * 1024U, stm32f7_memory_kind::sram, k_stm32f7_all_masters,
         k_stm32f7_all_masters, true},
        {"sram2", 0x2004C000U, 16U * 1024U, stm32f7_memory_kind::sram, k_stm32f7_all_masters,
         k_stm32f7_all_masters, true},
        {"backup_sram", 0x40024000U, 4U * 1024U, stm32f7_memory_kind::backup_sram,
         static_cast<std::uint8_t>(k_stm32f7_all_masters& static_cast<std::uint8_t>(
             ~stm32f7_master_bit(stm32f7_bus_master::dma1))),
         static_cast<std::uint8_t>(k_stm32f7_all_masters& static_cast<std::uint8_t>(
             ~stm32f7_master_bit(stm32f7_bus_master::dma1))),
         false},
    }};

/// @brief Index of the region that wholly contains `[addr, addr + size)`, or
///        @ref k_stm32f746_region_count when no single region does. `size == 0` is rejected.
/// An index, not a pointer, keeps the helpers usable in constant expressions under UBSan.
[[nodiscard]] constexpr std::size_t stm32f746_region_index(std::uintptr_t addr,
                                                           std::size_t size) noexcept
{
    if (size == 0U)
    {
        return k_stm32f746_region_count;
    }
    for (std::size_t i = 0U; i < k_stm32f746_region_count; ++i)
    {
        const stm32f7_memory_region& r = k_stm32f746_memory_regions[i];
        if (addr >= r.base && (addr - r.base) < r.size && size <= (r.size - (addr - r.base)))
        {
            return i;
        }
    }
    return k_stm32f746_region_count;
}

/// @brief Region that wholly contains the span, or nullptr.
[[nodiscard]] constexpr const stm32f7_memory_region*
stm32f746_find_region(std::uintptr_t addr, std::size_t size) noexcept
{
    const std::size_t i = stm32f746_region_index(addr, size);
    return (i < k_stm32f746_region_count) ? &k_stm32f746_memory_regions[i] : nullptr;
}

/// @brief True when @p master can read (or, with @p write, write) the whole span.
[[nodiscard]] constexpr bool stm32f746_dma_reachable(stm32f7_bus_master master, std::uintptr_t addr,
                                                     std::size_t size, bool write) noexcept
{
    const std::size_t i = stm32f746_region_index(addr, size);
    if (i >= k_stm32f746_region_count)
    {
        return false;
    }
    const stm32f7_memory_region& r = k_stm32f746_memory_regions[i];
    const std::uint8_t mask = write ? r.write_masters : r.read_masters;
    return (mask & stm32f7_master_bit(master)) != 0U;
}

/// @brief True when a DMA buffer at the span needs D-cache clean/invalidate under the default
///        memory map. False for TCM, which the cache never covers, and for unknown spans.
[[nodiscard]] constexpr bool stm32f746_needs_cache_maintenance(std::uintptr_t addr,
                                                               std::size_t size) noexcept
{
    const std::size_t i = stm32f746_region_index(addr, size);
    return i < k_stm32f746_region_count && k_stm32f746_memory_regions[i].dcache_default;
}

/// @brief True when a cacheable DMA span starts and ends on 32-byte line boundaries, so cache
///        invalidation cannot discard a neighbour's dirty data. Always true for TCM spans.
[[nodiscard]] constexpr bool stm32f746_dma_buffer_line_safe(std::uintptr_t addr,
                                                            std::size_t size) noexcept
{
    if (stm32f746_region_index(addr, size) >= k_stm32f746_region_count)
    {
        return false;
    }
    if (!stm32f746_needs_cache_maintenance(addr, size))
    {
        return true;
    }
    return (addr % k_stm32f7_dcache_line_bytes) == 0U && (size % k_stm32f7_dcache_line_bytes) == 0U;
}

static_assert(!stm32f746_dma_reachable(stm32f7_bus_master::dma2, 0x00000000U, 4U, true),
              "ITCM RAM is not on AHBS (RM0385 §2.1.6)");
static_assert(stm32f746_dma_reachable(stm32f7_bus_master::eth_dma, 0x20000000U, 4U, true),
              "DTCM is reachable by the Ethernet DMA through AHBS (RM0385 §2.1.10)");
static_assert(!stm32f746_needs_cache_maintenance(0x2000FFE0U, 32U), "DTCM is never cached");
static_assert(stm32f746_needs_cache_maintenance(0x20010000U, 32U), "SRAM1 is WBWA by default");
static_assert(stm32f746_region_index(0x2000FFF0U, 32U) == k_stm32f746_region_count,
              "a span crossing DTCM into SRAM1 is two regions and is rejected");

} // namespace hephaestus::drivers
