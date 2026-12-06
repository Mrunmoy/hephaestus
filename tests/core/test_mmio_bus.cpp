// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/mmio_bus.hpp"
#include "sim_mmio_bus.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

TEST(core_mmio_bus, direct_bus_reads_writes_all_widths_and_detects_null_base)
{
    alignas(4) std::array<std::uint32_t, 4> backing{};
    const auto base = reinterpret_cast<std::uintptr_t>(backing.data());

    ::hephaestus::core::direct_mmio_bus bus;
    EXPECT_FALSE(bus.had_bus_fault());

    bus.write32(base, 0U, 0x12345678U);
    EXPECT_EQ(bus.read32(base, 0U), 0x12345678U);

    bus.set_bits32(base, 4U, 0x00FF0001U);
    bus.modify32(base, 4U, 0x00FF0000U, 0x00A00010U);
    EXPECT_EQ(bus.read32(base, 4U), 0x00A00011U);
    bus.clear_bits32(base, 4U, 0x00000001U);
    EXPECT_EQ(bus.read32(base, 4U), 0x00A00010U);

    bus.write16(base, 8U, 0xBEEFU);
    bus.write16(base, 10U, 0xCAFEU);
    EXPECT_EQ(bus.read16(base, 8U), 0xBEEFU);
    EXPECT_EQ(bus.read16(base, 10U), 0xCAFEU);

    bus.write8(base, 12U, 0x5AU);
    EXPECT_EQ(bus.read8(base, 12U), 0x5AU);

    bus.read_discard32(base, 0U);
    EXPECT_FALSE(bus.had_bus_fault());

    // Null base latches fault instead of dereferencing nullptr.
    EXPECT_EQ(bus.read32(0U, 0U), 0U);
    EXPECT_TRUE(bus.had_bus_fault());
    bus.clear_bus_fault();
    EXPECT_FALSE(bus.had_bus_fault());
    bus.write8(0U, 0U, 0xFFU);
    EXPECT_TRUE(bus.had_bus_fault());
}

TEST(core_mmio_bus, mapped_bus_enforces_bounds_alignment_and_write_permissions)
{
    constexpr std::uintptr_t k_phys_uart = 0x40011000U;
    constexpr std::uintptr_t k_virt_uart = 0x90000000U;
    constexpr std::uintptr_t k_phys_rom = 0x40020000U;
    constexpr std::uintptr_t k_virt_rom = 0x90010000U;

    ::hephaestus::sim::sim_mmio_bus sim;
    sim.add_window(k_virt_uart, 0x100U, "uart_virt");
    sim.add_window(k_virt_rom, 0x40U, "rom_virt");
    sim.poke32(k_virt_rom, 0x00U, 0xDEADBEEFU);

    ::hephaestus::core::mapped_mmio_bus mapped(&sim);

    // Invalid regions rejected.
    EXPECT_EQ(mapped.add_region({0U, k_virt_uart, 0x100U, true, true}),
              ::hephaestus::hal::error::k_invalid);
    EXPECT_EQ(mapped.add_region({k_phys_uart, k_virt_uart, 0U, true, true}),
              ::hephaestus::hal::error::k_invalid);

    // Valid registrations.
    ASSERT_EQ(mapped.add_region({k_phys_uart, k_virt_uart, 0x100U, true, true}),
              ::hephaestus::hal::error::k_ok);
    ASSERT_EQ(mapped.add_region({k_phys_rom, k_virt_rom, 0x40U, false, true}),
              ::hephaestus::hal::error::k_ok);

    // Overlapping physical range rejected.
    EXPECT_EQ(mapped.add_region({k_phys_uart + 0x20U, k_virt_uart + 0x20U, 0x40U, true, true}),
              ::hephaestus::hal::error::k_busy);

    // Authorized RW translation succeeds.
    mapped.write32(k_phys_uart, 0x0CU, 0x11223344U);
    EXPECT_FALSE(mapped.had_bus_fault());
    EXPECT_EQ(sim.peek32(k_virt_uart, 0x0CU), 0x11223344U);
    EXPECT_EQ(mapped.read32(k_phys_uart, 0x0CU), 0x11223344U);

    // Read-only window allows read, blocks write with k_perm.
    EXPECT_EQ(mapped.read32(k_phys_rom, 0x00U), 0xDEADBEEFU);
    EXPECT_FALSE(mapped.had_bus_fault());
    mapped.write32(k_phys_rom, 0x00U, 0x0U);
    EXPECT_TRUE(mapped.had_bus_fault());
    EXPECT_EQ(mapped.last_fault_code(), ::hephaestus::hal::error::k_perm);
    EXPECT_EQ(sim.peek32(k_virt_rom, 0x00U), 0xDEADBEEFU);
    mapped.clear_bus_fault();

    // Unaligned access blocked.
    [[maybe_unused]] const auto unaligned = mapped.read32(k_phys_uart, 0x02U);
    EXPECT_TRUE(mapped.had_bus_fault());
    EXPECT_EQ(mapped.last_fault_code(), ::hephaestus::hal::error::k_invalid);
    mapped.clear_bus_fault();

    // Out-of-bounds offset blocked.
    mapped.write32(k_phys_uart, 0x100U, 0x1U);
    EXPECT_TRUE(mapped.had_bus_fault());
    EXPECT_EQ(mapped.last_fault_code(), ::hephaestus::hal::error::k_invalid);
    mapped.clear_bus_fault();

    // Unmapped peripheral blocked.
    [[maybe_unused]] const auto missing = mapped.read32(0x50000000U, 0x00U);
    EXPECT_TRUE(mapped.had_bus_fault());
    EXPECT_EQ(mapped.last_fault_code(), ::hephaestus::hal::error::k_no_entry);
}

TEST(core_mmio_bus, mapped_bus_enforces_region_capacity)
{
    ::hephaestus::core::mapped_mmio_bus mapped;
    for (std::size_t i = 0U; i < ::hephaestus::core::mapped_mmio_bus::k_max_regions; ++i)
    {
        const std::uintptr_t base = 0x40000000U + (i * 0x1000U);
        ASSERT_EQ(mapped.add_region({base, base + 0x10000000U, 0x100U, true, true}),
                  ::hephaestus::hal::error::k_ok);
    }
    EXPECT_EQ(mapped.add_region({0x50000000U, 0x60000000U, 0x100U, true, true}),
              ::hephaestus::hal::error::k_no_mem);
}
