// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/mmio_bus.hpp"

#include <limits>

namespace hephaestus::core
{

namespace
{

[[nodiscard]] bool addr_overflows(std::uintptr_t base, std::uintptr_t addend) noexcept
{
    return addend > (std::numeric_limits<std::uintptr_t>::max() - base);
}

} // namespace

// ── mmio_bus non-virtual helpers ─────────────────────────────
void mmio_bus::set_bits32(std::uintptr_t base, std::uint32_t offset, std::uint32_t mask) noexcept
{
    const std::uint32_t value = read32(base, offset);
    write32(base, offset, value | mask);
}

void mmio_bus::clear_bits32(std::uintptr_t base, std::uint32_t offset, std::uint32_t mask) noexcept
{
    const std::uint32_t value = read32(base, offset);
    write32(base, offset, value & ~mask);
}

void mmio_bus::modify32(std::uintptr_t base, std::uint32_t offset, std::uint32_t clear_mask,
                        std::uint32_t set_mask) noexcept
{
    const std::uint32_t value = read32(base, offset);
    write32(base, offset, (value & ~clear_mask) | set_mask);
}

void mmio_bus::read_discard32(std::uintptr_t base, std::uint32_t offset) noexcept
{
    [[maybe_unused]] const std::uint32_t discarded = read32(base, offset);
}

// ── direct_mmio_bus ──────────────────────────────────────────
std::uint8_t direct_mmio_bus::read8(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return 0U;
    }
    return *reinterpret_cast<const volatile std::uint8_t*>(base + off);
}

void direct_mmio_bus::write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return;
    }
    *reinterpret_cast<volatile std::uint8_t*>(base + off) = value;
}

std::uint16_t direct_mmio_bus::read16(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return 0U;
    }
    return *reinterpret_cast<const volatile std::uint16_t*>(base + off);
}

void direct_mmio_bus::write16(std::uintptr_t base, std::uint32_t offset,
                              std::uint16_t value) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return;
    }
    *reinterpret_cast<volatile std::uint16_t*>(base + off) = value;
}

std::uint32_t direct_mmio_bus::read32(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return 0U;
    }
    return *reinterpret_cast<const volatile std::uint32_t*>(base + off);
}

void direct_mmio_bus::write32(std::uintptr_t base, std::uint32_t offset,
                              std::uint32_t value) noexcept
{
    const std::uintptr_t off = static_cast<std::uintptr_t>(offset);
    if (base == 0U || addr_overflows(base, off))
    {
        m_bus_fault = true;
        return;
    }
    *reinterpret_cast<volatile std::uint32_t*>(base + off) = value;
}

bool direct_mmio_bus::had_bus_fault() const noexcept
{
    return m_bus_fault;
}

void direct_mmio_bus::clear_bus_fault() noexcept
{
    m_bus_fault = false;
}

// ── mapped_mmio_bus ──────────────────────────────────────────
mapped_mmio_bus::mapped_mmio_bus(mmio_bus* backing) noexcept
    : m_backing(backing)
{
}

std::int32_t mapped_mmio_bus::add_region(const mmio_region& region) noexcept
{
    if (region.phys_base == 0U || region.virt_base == 0U || region.size_bytes == 0U)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uintptr_t span = static_cast<std::uintptr_t>(region.size_bytes);
    if (addr_overflows(region.phys_base, span) || addr_overflows(region.virt_base, span))
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (m_region_count >= k_max_regions)
    {
        return ::hephaestus::hal::error::k_no_mem;
    }

    const std::uintptr_t new_end = region.phys_base + span;
    for (std::size_t i = 0U; i < m_region_count; ++i)
    {
        const mmio_region& existing = m_regions[i];
        const std::uintptr_t existing_end =
            existing.phys_base + static_cast<std::uintptr_t>(existing.size_bytes);
        if (region.phys_base < existing_end && existing.phys_base < new_end)
        {
            return ::hephaestus::hal::error::k_busy;
        }
    }

    m_regions[m_region_count] = region;
    ++m_region_count;
    return ::hephaestus::hal::error::k_ok;
}

void mapped_mmio_bus::clear_regions() noexcept
{
    m_region_count = 0U;
    clear_bus_fault();
}

std::size_t mapped_mmio_bus::region_count() const noexcept
{
    return m_region_count;
}

const mmio_region* mapped_mmio_bus::resolve(std::uintptr_t base, std::uint32_t offset,
                                            std::uint32_t width, bool write) noexcept
{
    if (base == 0U || addr_overflows(base, static_cast<std::uintptr_t>(offset)))
    {
        m_bus_fault = true;
        m_last_fault_addr = base;
        m_last_fault_code = ::hephaestus::hal::error::k_invalid;
        return nullptr;
    }

    for (std::size_t i = 0U; i < m_region_count; ++i)
    {
        const mmio_region& region = m_regions[i];
        if (base < region.phys_base)
        {
            continue;
        }
        const std::uintptr_t delta_ptr = base - region.phys_base;
        if (delta_ptr >= static_cast<std::uintptr_t>(region.size_bytes))
        {
            continue;
        }
        const std::uint32_t delta = static_cast<std::uint32_t>(delta_ptr);
        if (offset > region.size_bytes - delta || width > region.size_bytes - delta - offset)
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_invalid;
            return nullptr;
        }
        const std::uint32_t total_offset = delta + offset;
        if (region.require_natural_alignment && (total_offset % width) != 0U)
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_invalid;
            return nullptr;
        }
        if (write && !region.writable)
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_perm;
            return nullptr;
        }
        return &region;
    }

    m_bus_fault = true;
    m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
    m_last_fault_code = ::hephaestus::hal::error::k_no_entry;
    return nullptr;
}

std::uint8_t mapped_mmio_bus::read8(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const mmio_region* region = resolve(base, offset, 1U, false);
    if (region == nullptr)
    {
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        const std::uint8_t val = m_backing->read8(region->virt_base, rel);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return val;
    }
    return *reinterpret_cast<const volatile std::uint8_t*>(region->virt_base +
                                                           static_cast<std::uintptr_t>(rel));
}

void mapped_mmio_bus::write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept
{
    const mmio_region* region = resolve(base, offset, 1U, true);
    if (region == nullptr)
    {
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        m_backing->write8(region->virt_base, rel, value);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return;
    }
    *reinterpret_cast<volatile std::uint8_t*>(region->virt_base +
                                              static_cast<std::uintptr_t>(rel)) = value;
}

std::uint16_t mapped_mmio_bus::read16(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const mmio_region* region = resolve(base, offset, 2U, false);
    if (region == nullptr)
    {
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        const std::uint16_t val = m_backing->read16(region->virt_base, rel);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return val;
    }
    return *reinterpret_cast<const volatile std::uint16_t*>(region->virt_base +
                                                            static_cast<std::uintptr_t>(rel));
}

void mapped_mmio_bus::write16(std::uintptr_t base, std::uint32_t offset,
                              std::uint16_t value) noexcept
{
    const mmio_region* region = resolve(base, offset, 2U, true);
    if (region == nullptr)
    {
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        m_backing->write16(region->virt_base, rel, value);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return;
    }
    *reinterpret_cast<volatile std::uint16_t*>(region->virt_base +
                                               static_cast<std::uintptr_t>(rel)) = value;
}

std::uint32_t mapped_mmio_bus::read32(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const mmio_region* region = resolve(base, offset, 4U, false);
    if (region == nullptr)
    {
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        const std::uint32_t val = m_backing->read32(region->virt_base, rel);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return val;
    }
    return *reinterpret_cast<const volatile std::uint32_t*>(region->virt_base +
                                                            static_cast<std::uintptr_t>(rel));
}

void mapped_mmio_bus::write32(std::uintptr_t base, std::uint32_t offset,
                              std::uint32_t value) noexcept
{
    const mmio_region* region = resolve(base, offset, 4U, true);
    if (region == nullptr)
    {
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - region->phys_base) + offset;
    if (m_backing != nullptr)
    {
        m_backing->write32(region->virt_base, rel, value);
        if (m_backing->had_bus_fault())
        {
            m_bus_fault = true;
            m_last_fault_addr = base + static_cast<std::uintptr_t>(offset);
            m_last_fault_code = ::hephaestus::hal::error::k_io;
        }
        return;
    }
    *reinterpret_cast<volatile std::uint32_t*>(region->virt_base +
                                               static_cast<std::uintptr_t>(rel)) = value;
}

bool mapped_mmio_bus::had_bus_fault() const noexcept
{
    return m_bus_fault;
}

void mapped_mmio_bus::clear_bus_fault() noexcept
{
    m_bus_fault = false;
    m_last_fault_addr = 0U;
    m_last_fault_code = ::hephaestus::hal::error::k_ok;
}

std::uintptr_t mapped_mmio_bus::last_fault_addr() const noexcept
{
    return m_last_fault_addr;
}

std::int32_t mapped_mmio_bus::last_fault_code() const noexcept
{
    return m_last_fault_code;
}

} // namespace hephaestus::core
