// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "soc_env.hpp"

#include "hephaestus/hal/cache_a9.hpp"
#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/platform_clock.hpp"

#include <type_traits>

namespace hephaestus::soc
{
namespace
{

class zynq_irq_guard final : public core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override
    {
        return hal::irq_adapter_disable();
    }

    void unlock(std::uint32_t state) noexcept override
    {
        hal::irq_adapter_restore(state);
    }
};

class zynq_irq_controller final : public core::irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override
    {
        hal::irq_adapter_line_enable(irq, priority);
    }

    void disable_line(std::uint32_t irq) noexcept override
    {
        hal::irq_adapter_line_disable(irq);
    }
};

class zynq_a9_cache_ops final : public core::dma_cache_ops
{
public:
    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override
    {
        hal::cache_clean_data(static_cast<std::uint32_t>(addr), static_cast<std::uint32_t>(size));
    }

    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override
    {
        hal::cache_invalidate_data(static_cast<std::uint32_t>(addr),
                                   static_cast<std::uint32_t>(size));
    }

    void data_memory_barrier() noexcept override
    {
        __asm volatile("dmb" ::: "memory");
    }

    void data_sync_barrier() noexcept override
    {
        __asm volatile("dsb" ::: "memory");
    }

    [[nodiscard]] std::size_t maintenance_line_bytes() const noexcept override
    {
        return 32U;
    }
};

core::direct_mmio_bus s_bus{};
zynq_irq_guard s_irq_guard{};
zynq_irq_controller s_irqs{};
zynq_a9_cache_ops s_cache{};

class busy_wait_clock final : public core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        return 0U;
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        // Pure-CPU delay (~650 MHz Cortex-A9): safe in EL0 user-space and EL1 bare-metal.
        for (std::uint32_t i = 0U; i < us; ++i)
        {
            for (std::uint32_t j = 0U; j < 162U; ++j)
            {
                __asm volatile("nop");
            }
        }
    }
};

busy_wait_clock s_clock{};
drivers::zynq_slcr_clock_gate s_slcr{drivers::k_zynq7000_slcr_desc, s_bus, s_irq_guard,
                                     &::system_core_clock};
core::environment s_env{
    &s_bus, &s_irq_guard, &s_irqs, &s_slcr, &s_cache, &s_clock, core::execution_domain::bare_metal};

static_assert(std::is_trivially_destructible_v<core::direct_mmio_bus>);
static_assert(std::is_trivially_destructible_v<zynq_irq_guard>);
static_assert(std::is_trivially_destructible_v<zynq_irq_controller>);
static_assert(std::is_trivially_destructible_v<zynq_a9_cache_ops>);
static_assert(std::is_trivially_destructible_v<busy_wait_clock>);
static_assert(std::is_trivially_destructible_v<drivers::zynq_slcr_clock_gate>);

} // namespace

core::environment& env() noexcept
{
    return s_env;
}

drivers::zynq_slcr_clock_gate& slcr_gate() noexcept
{
    return s_slcr;
}

} // namespace hephaestus::soc
