// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gpio.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
// GPIO peripheral base addresses (each port is 0x400 apart)
constexpr std::uint32_t k_gpio_base_a = 0x58020000;
constexpr std::uint32_t k_gpio_port_stride = 0x0400;

// GPIO register offsets
constexpr std::uint32_t k_moder = 0x00;
constexpr std::uint32_t k_otyper = 0x04;
constexpr std::uint32_t k_ospeedr = 0x08;
constexpr std::uint32_t k_pupdr = 0x0C;
constexpr std::uint32_t k_idr = 0x10;
constexpr std::uint32_t k_odr = 0x14;
constexpr std::uint32_t k_bsrr = 0x18;
constexpr std::uint32_t k_afrl = 0x20;
constexpr std::uint32_t k_afrh = 0x24;

std::uint32_t port_base(::hephaestus::hal::gpio_port port)
{
    return k_gpio_base_a + static_cast<std::uint8_t>(port) * k_gpio_port_stride;
}

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

// Interrupt guard: save PRIMASK and disable IRQs
std::uint32_t disable_irq()
{
    std::uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

void restore_irq(std::uint32_t primask)
{
    __asm volatile("msr primask, %0" ::"r"(primask) : "memory");
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── output ───────────────────────────────────────────────────
void gpio_init(const gpio_config& config)
{
    std::uint32_t base = port_base(config.port);
    std::uint32_t pin = config.pin;

    std::uint32_t saved = disable_irq();

    // Mode (2 bits per pin)
    std::uint32_t tmp = reg(base + k_moder);
    tmp &= ~(0x3U << (pin * 2));
    tmp |= (static_cast<std::uint32_t>(config.mode) << (pin * 2));
    reg(base + k_moder) = tmp;

    // Output type (1 bit per pin)
    tmp = reg(base + k_otyper);
    tmp &= ~(1U << pin);
    tmp |= (static_cast<std::uint32_t>(config.output_type) << pin);
    reg(base + k_otyper) = tmp;

    // Speed (2 bits per pin)
    tmp = reg(base + k_ospeedr);
    tmp &= ~(0x3U << (pin * 2));
    tmp |= (static_cast<std::uint32_t>(config.speed) << (pin * 2));
    reg(base + k_ospeedr) = tmp;

    // Pull-up/pull-down (2 bits per pin)
    tmp = reg(base + k_pupdr);
    tmp &= ~(0x3U << (pin * 2));
    tmp |= (static_cast<std::uint32_t>(config.pull) << (pin * 2));
    reg(base + k_pupdr) = tmp;

    // Alternate function (4 bits per pin, split across AFRL and AFRH)
    if (config.mode == pin_mode::alternate_function)
    {
        std::uint32_t afr_offset = (pin < 8) ? k_afrl : k_afrh;
        std::uint32_t shift = (pin % 8) * 4;
        tmp = reg(base + afr_offset);
        tmp &= ~(0xFU << shift);
        tmp |= (static_cast<std::uint32_t>(config.alternate_function) << shift);
        reg(base + afr_offset) = tmp;
    }

    restore_irq(saved);
}

void gpio_set(gpio_port port, std::uint8_t pin)
{
    reg(port_base(port) + k_bsrr) = (1U << pin);
}

void gpio_clear(gpio_port port, std::uint8_t pin)
{
    reg(port_base(port) + k_bsrr) = (1U << (pin + 16));
}

void gpio_toggle(gpio_port port, std::uint8_t pin)
{
    std::uint32_t base = port_base(port);
    std::uint32_t saved = disable_irq();
    reg(base + k_odr) ^= (1U << pin);
    restore_irq(saved);
}

// ── input ────────────────────────────────────────────────────
bool gpio_read(gpio_port port, std::uint8_t pin)
{
    return (reg(port_base(port) + k_idr) & (1U << pin)) != 0;
}

void gpio_reset_pin(gpio_port port, std::uint8_t pin)
{
    if (pin >= 16U)
    {
        return;
    }

    std::uint32_t base = port_base(port);
    std::uint32_t shift = static_cast<std::uint32_t>(pin) * 2U;
    std::uint32_t saved = disable_irq();

    reg(base + k_moder) &= ~(0x3U << shift);
    reg(base + k_otyper) &= ~(1U << pin);
    reg(base + k_ospeedr) &= ~(0x3U << shift);
    reg(base + k_pupdr) &= ~(0x3U << shift);

    std::uint32_t afr_offset = (pin < 8U) ? k_afrl : k_afrh;
    std::uint32_t afr_shift = static_cast<std::uint32_t>(pin % 8U) * 4U;
    reg(base + afr_offset) &= ~(0xFU << afr_shift);

    restore_irq(saved);
}
} // namespace hal
} // namespace hephaestus
