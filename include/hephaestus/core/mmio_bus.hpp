// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file mmio_bus.hpp
/// @brief Memory-mapped register bus abstraction supporting physical, mapped user-space,
///        and simulated register environments without dynamic allocation.

#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::core
{

/// @brief Abstract MMIO bus seam for register-level peripheral drivers.
/// @note Protected non-virtual destructor intentionally omits deleting-destructor
///       emission so freestanding targets never reference operator delete.
class mmio_bus
{
public:
    // ── register reads and writes ────────────────────────────
    [[nodiscard]] virtual std::uint8_t read8(std::uintptr_t base,
                                             std::uint32_t offset) noexcept = 0;
    virtual void write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept = 0;

    [[nodiscard]] virtual std::uint16_t read16(std::uintptr_t base,
                                               std::uint32_t offset) noexcept = 0;
    virtual void write16(std::uintptr_t base, std::uint32_t offset,
                         std::uint16_t value) noexcept = 0;

    [[nodiscard]] virtual std::uint32_t read32(std::uintptr_t base,
                                               std::uint32_t offset) noexcept = 0;
    virtual void write32(std::uintptr_t base, std::uint32_t offset,
                         std::uint32_t value) noexcept = 0;

    // ── fault reporting ──────────────────────────────────────
    [[nodiscard]] virtual bool had_bus_fault() const noexcept = 0;
    virtual void clear_bus_fault() noexcept = 0;

    // ── non-virtual helpers ──────────────────────────────────
    void set_bits32(std::uintptr_t base, std::uint32_t offset, std::uint32_t mask) noexcept;
    void clear_bits32(std::uintptr_t base, std::uint32_t offset, std::uint32_t mask) noexcept;
    void modify32(std::uintptr_t base, std::uint32_t offset, std::uint32_t clear_mask,
                  std::uint32_t set_mask) noexcept;
    void read_discard32(std::uintptr_t base, std::uint32_t offset) noexcept;

protected:
    ~mmio_bus() noexcept = default;
};

/// @brief Direct physical volatile MMIO bus for privileged bare-metal and RTOS execution.
class direct_mmio_bus final : public mmio_bus
{
public:
    [[nodiscard]] std::uint8_t read8(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept override;

    [[nodiscard]] std::uint16_t read16(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write16(std::uintptr_t base, std::uint32_t offset, std::uint16_t value) noexcept override;

    [[nodiscard]] std::uint32_t read32(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value) noexcept override;

    [[nodiscard]] bool had_bus_fault() const noexcept override;
    void clear_bus_fault() noexcept override;

private:
    bool m_bus_fault{false};
};

/// @brief Authorized MMIO window descriptor for mapped user-space or MPU-isolated execution.
struct mmio_region
{
    std::uintptr_t phys_base{0U};
    std::uintptr_t virt_base{0U};
    std::uint32_t size_bytes{0U};
    bool writable{true};
    bool require_natural_alignment{true};
};

/// @brief Bounds-checked, permission-checked MMIO bus mapping physical peripheral bases to
///        authorised virtual windows (UIO, /dev/mem, or RTOS user-space tasks).
class mapped_mmio_bus final : public mmio_bus
{
public:
    static constexpr std::size_t k_max_regions = 16U;

    /// @brief Construct directly writing through translated virtual addresses.
    mapped_mmio_bus() noexcept = default;

    /// @brief Construct forwarding translated virtual accesses to @p backing (for testing/bridges).
    explicit mapped_mmio_bus(mmio_bus* backing) noexcept;

    [[nodiscard]] std::int32_t add_region(const mmio_region& region) noexcept;
    void clear_regions() noexcept;
    [[nodiscard]] std::size_t region_count() const noexcept;

    [[nodiscard]] std::uint8_t read8(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept override;

    [[nodiscard]] std::uint16_t read16(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write16(std::uintptr_t base, std::uint32_t offset, std::uint16_t value) noexcept override;

    [[nodiscard]] std::uint32_t read32(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value) noexcept override;

    [[nodiscard]] bool had_bus_fault() const noexcept override;
    void clear_bus_fault() noexcept override;

    [[nodiscard]] std::uintptr_t last_fault_addr() const noexcept;
    [[nodiscard]] std::int32_t last_fault_code() const noexcept;

private:
    const mmio_region* resolve(std::uintptr_t base, std::uint32_t offset, std::uint32_t width,
                               bool write) noexcept;

    std::array<mmio_region, k_max_regions> m_regions{};
    std::size_t m_region_count{0U};
    mmio_bus* m_backing{nullptr};
    bool m_bus_fault{false};
    std::uintptr_t m_last_fault_addr{0U};
    std::int32_t m_last_fault_code{::hephaestus::hal::error::k_ok};
};

} // namespace hephaestus::core
