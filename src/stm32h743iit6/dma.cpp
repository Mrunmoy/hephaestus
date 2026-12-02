// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 DMA stub
//
// The Zynq PS has a DMA controller (DMAC, PL330) but it is not used
// in the current PYNQ-Z2 port. All functions are no-ops.

#include "hephaestus/hal/dma.hpp"

namespace hephaestus
{
namespace hal
{
// ── transfer ─────────────────────────────────────────────────
void dma_init(const dma_config& /* config */) {}

void dma_start(dma_controller /* controller */, dma_stream /* stream */,
               std::uint32_t /* peripheral_addr */, std::uint32_t /* memory_addr */,
               std::uint16_t /* count */, dma_callback_fn /* callback */, void* /* arg */)
{
}

void dma_stop(dma_controller /* controller */, dma_stream /* stream */) {}
bool dma_is_busy(dma_controller /* controller */, dma_stream /* stream */)
{
    return false;
}
std::uint16_t dma_remaining(dma_controller /* controller */, dma_stream /* stream */)
{
    return 0;
}
// ── interrupt ────────────────────────────────────────────────
void dma_interrupt_enable(dma_controller /* controller */, dma_stream /* stream */) {}
void dma_interrupt_disable(dma_controller /* controller */, dma_stream /* stream */) {}
void dma_clear_flags(dma_controller /* controller */, std::uint8_t /* stream */) {}
} // namespace hal
} // namespace hephaestus
