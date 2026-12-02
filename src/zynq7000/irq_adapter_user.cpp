// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// User-image HAL: no GIC MMIO, no cpsid. Kernel owns the GIC; the owner
// arms lines with irq_attach / irq_complete. Single-threaded owner assumes
// the line stays masked between notify and irq_complete.

#include "hephaestus/hal/irq_adapter.hpp"

namespace hephaestus
{
namespace hal
{
std::uint32_t irq_adapter_disable()
{
    return 0;
}

void irq_adapter_restore(std::uint32_t /* cookie */) {}

void irq_adapter_line_enable(std::uint32_t /* irq */, std::uint8_t /* priority */) {}

void irq_adapter_line_disable(std::uint32_t /* irq */) {}
} // namespace hal
} // namespace hephaestus
