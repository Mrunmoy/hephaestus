// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/dma.hpp"

#include "hephaestus/drivers/dma_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_dma_v2 s_dma{hephaestus::drivers::k_stm32h743_dma_desc,
                                        hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_dma_v2>);
} // namespace

namespace hephaestus::soc
{
drivers::stm32_dma_v2& dma_driver() noexcept
{
    return s_dma;
}
} // namespace hephaestus::soc

namespace hephaestus
{
namespace hal
{

void dma_init(const dma_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.init_stream(config);
}

void dma_start(dma_controller controller, dma_stream stream, std::uint32_t peripheral_addr,
               std::uint32_t memory_addr, std::uint16_t count, dma_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.start_transfer(
        controller, stream, peripheral_addr, memory_addr, count, callback, arg);
}

void dma_stop(dma_controller controller, dma_stream stream)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.stop_stream(controller, stream);
}

bool dma_is_busy(dma_controller controller, dma_stream stream)
{
    return s_dma.is_busy(controller, stream);
}

std::uint16_t dma_remaining(dma_controller controller, dma_stream stream)
{
    return s_dma.remaining(controller, stream);
}

void dma_interrupt_enable(dma_controller controller, dma_stream stream)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.enable_interrupt(controller, stream);
}

void dma_interrupt_disable(dma_controller controller, dma_stream stream)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.disable_interrupt(controller, stream);
}

void dma_clear_flags(dma_controller controller, std::uint8_t stream)
{
    [[maybe_unused]] const std::int32_t rc = s_dma.clear_flags(controller, stream);
}

std::int32_t bdma_copy(const void* src, void* dst, std::uint16_t bytes) noexcept
{
    if (src == nullptr || dst == nullptr || bytes == 0U)
    {
        return error::k_invalid;
    }
    return soc::bdma_driver().copy_m2m(0U, reinterpret_cast<std::uintptr_t>(src),
                                       reinterpret_cast<std::uintptr_t>(dst), bytes, 1000000U);
}

std::int32_t bdma_arm(std::uint8_t channel, std::uint8_t request, std::uintptr_t periph,
                      std::uintptr_t mem, std::uint16_t count) noexcept
{
    return soc::bdma_driver().arm(channel, request, periph, mem, count, false, true);
}

std::int32_t bdma_stop(std::uint8_t channel) noexcept
{
    return soc::bdma_driver().stop(channel);
}

} // namespace hal
} // namespace hephaestus

extern "C" void dma1_stream0_irq_handler()
{
    s_dma.handle_irq(0U, 0U);
}
extern "C" void dma1_stream1_irq_handler()
{
    s_dma.handle_irq(0U, 1U);
}
extern "C" void dma1_stream2_irq_handler()
{
    s_dma.handle_irq(0U, 2U);
}
extern "C" void dma1_stream3_irq_handler()
{
    s_dma.handle_irq(0U, 3U);
}
extern "C" void dma1_stream4_irq_handler()
{
    s_dma.handle_irq(0U, 4U);
}
extern "C" void dma1_stream5_irq_handler()
{
    s_dma.handle_irq(0U, 5U);
}
extern "C" void dma1_stream6_irq_handler()
{
    s_dma.handle_irq(0U, 6U);
}
extern "C" void dma1_stream7_irq_handler()
{
    s_dma.handle_irq(0U, 7U);
}

extern "C" void dma2_stream0_irq_handler()
{
    s_dma.handle_irq(1U, 0U);
}
extern "C" void dma2_stream1_irq_handler()
{
    s_dma.handle_irq(1U, 1U);
}
extern "C" void dma2_stream2_irq_handler()
{
    s_dma.handle_irq(1U, 2U);
}
extern "C" void dma2_stream3_irq_handler()
{
    s_dma.handle_irq(1U, 3U);
}
extern "C" void dma2_stream4_irq_handler()
{
    s_dma.handle_irq(1U, 4U);
}
extern "C" void dma2_stream5_irq_handler()
{
    s_dma.handle_irq(1U, 5U);
}
extern "C" void dma2_stream6_irq_handler()
{
    s_dma.handle_irq(1U, 6U);
}
extern "C" void dma2_stream7_irq_handler()
{
    s_dma.handle_irq(1U, 7U);
}
