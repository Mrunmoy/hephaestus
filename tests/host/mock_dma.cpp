// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock DMA implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/dma.cpp at link time.

#include "hephaestus/hal/dma.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void dma_init(const dma_config& config)
{
    ::hephaestus::test::g_dma_init_calls.push_back({
        static_cast<std::uint8_t>(config.controller),
        static_cast<std::uint8_t>(config.stream),
        static_cast<std::uint8_t>(config.channel),
        static_cast<std::uint8_t>(config.direction),
        static_cast<std::uint8_t>(config.peripheral_size),
        static_cast<std::uint8_t>(config.memory_size),
        config.peripheral_increment,
        config.memory_increment,
        static_cast<std::uint8_t>(config.priority),
        config.circular,
        config.peripheral_flow,
        config.half_transfer_interrupt,
    });
}

void dma_start(dma_controller controller, dma_stream stream, std::uint32_t peripheral_addr,
               std::uint32_t memory_addr, std::uint16_t count, dma_callback_fn callback, void* arg)
{
    ::hephaestus::test::g_dma_start_calls.push_back({
        static_cast<std::uint8_t>(controller),
        static_cast<std::uint8_t>(stream),
        peripheral_addr,
        memory_addr,
        count,
        reinterpret_cast<void*>(callback),
        arg,
    });
}

void dma_stop(dma_controller /* controller */, dma_stream /* stream */)
{
    ++::hephaestus::test::g_dma_stop_count;
}

bool dma_is_busy(dma_controller /* controller */, dma_stream /* stream */)
{
    return ::hephaestus::test::g_dma_busy;
}

std::uint16_t dma_remaining(dma_controller /* controller */, dma_stream /* stream */)
{
    return ::hephaestus::test::g_dma_remaining;
}

void dma_interrupt_enable(dma_controller /* controller */, dma_stream /* stream */)
{
    ++::hephaestus::test::g_dma_interrupt_enable_count;
}

void dma_interrupt_disable(dma_controller /* controller */, dma_stream /* stream */)
{
    ++::hephaestus::test::g_dma_interrupt_disable_count;
}

void dma_clear_flags(dma_controller controller, std::uint8_t stream)
{
    ::hephaestus::test::g_dma_clear_flags_calls.push_back({
        static_cast<std::uint8_t>(controller),
        stream,
    });
}
} // namespace hal
} // namespace hephaestus
