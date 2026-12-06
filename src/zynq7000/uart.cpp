// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS UART driver (Cadence UART IP) using the shared inline core so
// standalone images such as Elysium userapps/uart1-owner compile and link with
// only uart.cpp and irq_adapter_user.cpp (zero extra archive dependencies).

#include "hephaestus/hal/uart.hpp"

#include "hephaestus/drivers/detail/cadence_uart_core.hpp"
#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"
#include "hephaestus/hal/platform_clock.hpp"

#include <array>
#include <cstdint>
#include <type_traits>

namespace
{

constexpr std::uintptr_t k_uart0_base = 0xE0000000U;
constexpr std::uintptr_t k_uart1_base = 0xE0001000U;
constexpr std::uint32_t k_uart0_gic_id = 59U;
constexpr std::uint32_t k_uart1_gic_id = 82U;

class standalone_mmio_bus final : public hephaestus::core::mmio_bus
{
public:
    [[nodiscard]] std::uint8_t read8(std::uintptr_t base, std::uint32_t offset) noexcept override
    {
        return *reinterpret_cast<const volatile std::uint8_t*>(base + offset);
    }

    void write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept override
    {
        *reinterpret_cast<volatile std::uint8_t*>(base + offset) = value;
    }

    [[nodiscard]] std::uint16_t read16(std::uintptr_t base, std::uint32_t offset) noexcept override
    {
        return *reinterpret_cast<const volatile std::uint16_t*>(base + offset);
    }

    void write16(std::uintptr_t base, std::uint32_t offset, std::uint16_t value) noexcept override
    {
        *reinterpret_cast<volatile std::uint16_t*>(base + offset) = value;
    }

    [[nodiscard]] std::uint32_t read32(std::uintptr_t base, std::uint32_t offset) noexcept override
    {
        return *reinterpret_cast<const volatile std::uint32_t*>(base + offset);
    }

    void write32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value) noexcept override
    {
        *reinterpret_cast<volatile std::uint32_t*>(base + offset) = value;
    }

    [[nodiscard]] bool had_bus_fault() const noexcept override
    {
        return false;
    }

    void clear_bus_fault() noexcept override {}
};

class standalone_irq_guard final : public hephaestus::core::irq_guard_policy
{
public:
    [[nodiscard]] std::uint32_t lock() noexcept override
    {
        return hephaestus::hal::irq_adapter_disable();
    }

    void unlock(std::uint32_t state) noexcept override
    {
        hephaestus::hal::irq_adapter_restore(state);
    }
};

class standalone_irq_controller final : public hephaestus::core::irq_controller
{
public:
    void enable_line(std::uint32_t irq, std::uint8_t priority) noexcept override
    {
        hephaestus::hal::irq_adapter_line_enable(irq, priority);
    }

    void disable_line(std::uint32_t irq) noexcept override
    {
        hephaestus::hal::irq_adapter_line_disable(irq);
    }
};

class standalone_clock final : public hephaestus::core::monotonic_clock
{
public:
    [[nodiscard]] std::uint64_t now_us() noexcept override
    {
        return 0ULL;
    }

    void delay_us(std::uint32_t /* us */) noexcept override {}
};

standalone_mmio_bus s_bus{};
standalone_irq_guard s_irq_guard{};
standalone_irq_controller s_irqs{};
standalone_clock s_clock{};
std::array<hephaestus::drivers::detail::cadence_uart_state, 2U> s_ports{};

static_assert(std::is_trivially_destructible_v<standalone_mmio_bus>);
static_assert(std::is_trivially_destructible_v<standalone_irq_guard>);
static_assert(std::is_trivially_destructible_v<standalone_irq_controller>);
static_assert(std::is_trivially_destructible_v<standalone_clock>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::detail::cadence_uart_state>);

std::uint32_t uart_instance(hephaestus::hal::uart_id id) noexcept
{
    switch (id)
    {
        case hephaestus::hal::uart_id::uart0:
        case hephaestus::hal::uart_id::usart1: return 0U;
        default: return 1U;
    }
}

std::uintptr_t instance_base(std::uint32_t inst) noexcept
{
    return (inst == 0U) ? k_uart0_base : k_uart1_base;
}

std::uint32_t instance_gic_id(std::uint32_t inst) noexcept
{
    return (inst == 0U) ? k_uart0_gic_id : k_uart1_gic_id;
}

bool irqs_already_off() noexcept
{
    std::uint32_t cpsr = 0U;
    __asm volatile("mrs %0, cpsr" : "=r"(cpsr));
    return (cpsr & 0x80U) != 0U;
}

} // namespace

namespace hephaestus
{
namespace hal
{

void uart_init(const uart_config& config)
{
    const std::uint32_t inst = uart_instance(config.id);
    [[maybe_unused]] const std::int32_t rc = drivers::detail::cadence_uart_configure(
        s_bus, instance_base(inst), config, g_apb1_clock, s_ports[inst]);
}

void uart_put_char(uart_id id, char c)
{
    uart_write(id, &c, 1U);
}

void uart_write(uart_id id, const char* data, std::size_t length)
{
    const std::uint32_t inst = uart_instance(id);
    [[maybe_unused]] const std::int32_t rc = drivers::detail::cadence_uart_write(
        s_bus, s_irq_guard, s_irqs, s_clock, instance_base(inst), instance_gic_id(inst),
        s_ports[inst], data, length, irqs_already_off());
}

void uart_write_string(uart_id id, const char* str)
{
    if (str == nullptr)
    {
        return;
    }
    std::size_t length = 0U;
    while (str[length] != '\0')
    {
        ++length;
    }
    uart_write(id, str, length);
}

char uart_get_char(uart_id id)
{
    const std::uint32_t inst = uart_instance(id);
    char ch = 0;
    [[maybe_unused]] const std::int32_t rc = drivers::detail::cadence_uart_get_char(
        s_bus, s_clock, instance_base(inst), s_ports[inst], ch);
    return ch;
}

bool uart_try_get_char(uart_id id, char* c)
{
    const std::uint32_t inst = uart_instance(id);
    return drivers::detail::cadence_uart_try_get_char(s_bus, instance_base(inst), s_ports[inst], c);
}

void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg)
{
    const std::uint32_t inst = uart_instance(id);
    drivers::detail::cadence_uart_rx_interrupt_enable(s_bus, s_irq_guard, s_irqs,
                                                      instance_base(inst), instance_gic_id(inst),
                                                      s_ports[inst], notify_fn, arg);
}

void uart_rx_interrupt_disable(uart_id id)
{
    const std::uint32_t inst = uart_instance(id);
    drivers::detail::cadence_uart_rx_interrupt_disable(
        s_bus, s_irq_guard, s_irqs, instance_base(inst), instance_gic_id(inst), s_ports[inst]);
}

std::uint8_t uart_rx_buffer_count(uart_id id)
{
    const std::uint32_t inst = uart_instance(id);
    return static_cast<std::uint8_t>(s_ports[inst].rx_ring.size());
}

bool uart_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    std::uint32_t inst = 0U;
    if (gic_id == k_uart1_gic_id)
    {
        inst = 1U;
    }
    else if (gic_id != k_uart0_gic_id)
    {
        return false;
    }
    return drivers::detail::cadence_uart_handle_irq(s_bus, s_irqs, instance_base(inst), gic_id,
                                                    s_ports[inst]);
}

} // namespace hal
} // namespace hephaestus
