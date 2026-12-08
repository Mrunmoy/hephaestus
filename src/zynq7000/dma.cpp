// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/dma.hpp"

#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/periph_irq.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::pl330_dma s_pl330{hephaestus::drivers::k_zynq7000_pl330_desc,
                                       hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::pl330_dma>);
} // namespace

namespace hephaestus
{
namespace hal
{

void dma_init(const dma_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_pl330.init(config);
}

void dma_start(dma_controller /* controller */, dma_stream /* stream */,
               std::uint32_t peripheral_addr, std::uint32_t memory_addr, std::uint16_t count,
               dma_callback_fn callback, void* arg)
{
    // Preserve synchronous completion contract expected by legacy hal::dma_start callers
    // (e.g. Elysium app/pynq-dma-test); async callers use pl330_dma::start_async directly.
    [[maybe_unused]] const std::int32_t rc =
        s_pl330.start_blocking(peripheral_addr, memory_addr, count, callback, arg);
}

void dma_stop(dma_controller /* controller */, dma_stream /* stream */)
{
    [[maybe_unused]] const std::int32_t rc = s_pl330.stop();
}

bool dma_is_busy(dma_controller /* controller */, dma_stream /* stream */)
{
    return s_pl330.is_busy();
}

std::uint16_t dma_remaining(dma_controller /* controller */, dma_stream /* stream */)
{
    return s_pl330.remaining();
}

void dma_interrupt_enable(dma_controller /* controller */, dma_stream /* stream */)
{
    s_pl330.enable_interrupts();
}

void dma_interrupt_disable(dma_controller /* controller */, dma_stream /* stream */)
{
    s_pl330.disable_interrupts();
}

void dma_clear_flags(dma_controller /* controller */, std::uint8_t /* stream */)
{
    s_pl330.clear_interrupts();
}

bool dma_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    return s_pl330.handle_irq_by_gic_id(gic_id);
}

std::int32_t bdma_copy(const void* /* src */, void* /* dst */, std::uint16_t /* bytes */) noexcept
{
    return error::k_no_sys;
}

std::int32_t bdma_arm(std::uint8_t /* channel */, std::uint8_t /* request */,
                      std::uintptr_t /* periph */, std::uintptr_t /* mem */,
                      std::uint16_t /* count */) noexcept
{
    return error::k_no_sys;
}

std::int32_t bdma_stop(std::uint8_t /* channel */) noexcept
{
    return error::k_no_sys;
}

} // namespace hal
} // namespace hephaestus
