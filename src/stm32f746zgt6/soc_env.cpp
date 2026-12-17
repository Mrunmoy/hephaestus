// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "soc_env.hpp"

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/platform_clock.hpp"

#include <type_traits>

namespace hephaestus::soc
{
namespace
{

class primask_irq_guard final : public core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override
    {
        std::uint32_t primask = 0U;
        __asm volatile("mrs %0, primask" : "=r"(primask));
        __asm volatile("cpsid i" ::: "memory");
        return primask;
    }

    void unlock(std::uint32_t state) noexcept override
    {
        __asm volatile("msr primask, %0" ::"r"(state) : "memory");
    }
};

class nvic_irq_controller final : public core::irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override
    {
        constexpr std::uintptr_t k_nvic_ipr = 0xE000E400U;
        if (priority != 0U)
        {
            volatile auto* const ipr = reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr);
            ipr[irq] = priority;
        }
        constexpr std::uintptr_t k_nvic_iser = 0xE000E100U;
        volatile auto* const reg =
            reinterpret_cast<volatile std::uint32_t*>(k_nvic_iser + (irq / 32U) * 4U);
        *reg = 1U << (irq % 32U);
    }

    void disable_line(std::uint32_t irq) noexcept override
    {
        constexpr std::uintptr_t k_nvic_icer = 0xE000E180U;
        volatile auto* const reg =
            reinterpret_cast<volatile std::uint32_t*>(k_nvic_icer + (irq / 32U) * 4U);
        *reg = 1U << (irq % 32U);
    }
};

core::direct_mmio_bus s_bus{};
primask_irq_guard s_irq_guard{};
nvic_irq_controller s_irqs{};
drivers::cortex_m_barrier_cache_ops s_barriers{};
// RM0385 §2.1 / PM0253 §4.8: the M7 L1 D-cache needs by-address maintenance for DMA buffers
// outside DTCM.
drivers::cortex_m7_dcache_ops s_dcache{s_bus, s_barriers, core::execution_domain::bare_metal};

class busy_wait_clock final : public core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        return hal::clock_us();
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        // 216 MHz Cortex-M7. The dual-issue core can retire a spin iteration in about one cycle,
        // so 216 iterations per microsecond guarantees at least the requested delay (callers
        // such as the ES0290 §2.14.5 Ethernet settle need a lower bound, not precision).
        for (std::uint32_t i = 0U; i < us; ++i)
        {
            for (std::uint32_t j = 0U; j < 216U; ++j)
            {
                __asm volatile("nop");
            }
        }
    }
};

busy_wait_clock s_clock{};
drivers::stm32_rcc_clock_gate s_rcc{
    drivers::k_stm32f746_rcc_desc, s_bus,           s_irq_guard,
    &::system_core_clock,          &::g_apb1_clock, &::g_apb2_clock};
core::environment s_env{
    &s_bus, &s_irq_guard, &s_irqs, &s_rcc, &s_dcache, &s_clock, core::execution_domain::bare_metal};

static_assert(std::is_trivially_destructible_v<core::direct_mmio_bus>);
static_assert(std::is_trivially_destructible_v<primask_irq_guard>);
static_assert(std::is_trivially_destructible_v<nvic_irq_controller>);
static_assert(std::is_trivially_destructible_v<drivers::cortex_m_barrier_cache_ops>);
static_assert(std::is_trivially_destructible_v<drivers::cortex_m7_dcache_ops>);
static_assert(std::is_trivially_destructible_v<busy_wait_clock>);
static_assert(std::is_trivially_destructible_v<drivers::stm32_rcc_clock_gate>);

} // namespace

core::environment& env() noexcept
{
    return s_env;
}

drivers::stm32_rcc_clock_gate& rcc_gate() noexcept
{
    return s_rcc;
}

} // namespace hephaestus::soc
