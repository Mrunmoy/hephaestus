// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Kernel / standalone: critical sections via CPSR; line arming via GIC.

#include "hephaestus/hal/gic_spi.hpp"
#include "hephaestus/hal/irq_adapter.hpp"

namespace hephaestus
{
namespace hal
{
std::uint32_t irq_adapter_disable()
{
    std::uint32_t cpsr;
    __asm volatile("mrs %0, cpsr" : "=r"(cpsr));
    __asm volatile("cpsid i" ::: "memory");
    return cpsr;
}

void irq_adapter_restore(std::uint32_t cookie)
{
    __asm volatile("msr cpsr_c, %0" ::"r"(cookie) : "memory");
}

void irq_adapter_line_enable(std::uint32_t irq, std::uint8_t priority)
{
    gic_spi_enable(irq, priority);
}

void irq_adapter_line_disable(std::uint32_t irq)
{
    gic_spi_disable(irq);
}
} // namespace hal
} // namespace hephaestus
