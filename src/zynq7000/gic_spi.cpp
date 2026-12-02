// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gic_spi.hpp"

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_periph_base = 0xF8F00000u;
constexpr std::uint32_t k_gic_dist_base = k_periph_base + 0x1000u;
constexpr std::uint32_t k_gic_cpu_base = k_periph_base + 0x0100u;

constexpr std::uint32_t k_icddcr = k_gic_dist_base + 0x000u; // distributor control
constexpr std::uint32_t k_icdiser0 = k_gic_dist_base + 0x100u;
constexpr std::uint32_t k_icdicer0 = k_gic_dist_base + 0x180u;
constexpr std::uint32_t k_icdipr = k_gic_dist_base + 0x400u;
constexpr std::uint32_t k_icdiptr = k_gic_dist_base + 0x800u;

constexpr std::uint32_t k_iccicr = k_gic_cpu_base + 0x00u; // CPU interface control
constexpr std::uint32_t k_iccpmr = k_gic_cpu_base + 0x04u; // priority mask
constexpr std::uint32_t k_iccbpr = k_gic_cpu_base + 0x08u; // binary point

bool g_gic_ready = false;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── control ──────────────────────────────────────────────────
void gic_ensure_ready()
{
    if (g_gic_ready)
    {
        return;
    }

    // Distributor: enable Group0 + Group1 (secure + non-secure).
    // UG585 GIC; ARM IHI0048 GIC programmers' model.
    reg(k_icddcr) = 0x3u;

    // CPU interface: accept all priorities, no binary-point grouping.
    reg(k_iccpmr) = 0xFFu;
    reg(k_iccbpr) = 0u;
    reg(k_iccicr) = 0x3u;

    // Stuck active/RPR after OpenOCD soft-load is cleared in build.py
    // gic_neuter (ICDABR-scoped ICCEOIR only). Not done here: IHI0048 makes
    // EOI of a non-matching / inactive ID unpredictable, so driver init must
    // not sweep interrupt IDs.

    // Unmask IRQ in CPSR so WFI / peripheral SPIs can fire. Idempotent with
    // ::elysium::kernel::arch::set_interrupt_priorities() + exit_critical().
    __asm volatile("cpsie i" ::: "memory");

    g_gic_ready = true;
}

void gic_spi_enable(std::uint32_t irq, std::uint8_t priority)
{
    gic_ensure_ready();

    if (irq >= 32u)
    {
        *reinterpret_cast<volatile std::uint8_t*>(k_icdiptr + irq) = 0x01u; // CPU0
    }
    *reinterpret_cast<volatile std::uint8_t*>(k_icdipr + irq) = priority;
    const std::uint32_t reg_index = irq / 32u;
    const std::uint32_t bit_index = irq % 32u;
    reg(k_icdiser0 + reg_index * 4u) = (1u << bit_index);
}

void gic_spi_disable(std::uint32_t irq)
{
    const std::uint32_t reg_index = irq / 32u;
    const std::uint32_t bit_index = irq % 32u;
    reg(k_icdicer0 + reg_index * 4u) = (1u << bit_index);
}
} // namespace hal
} // namespace hephaestus
