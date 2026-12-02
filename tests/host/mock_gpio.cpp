// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock GPIO implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/gpio.cpp at link time.

#include "hephaestus/hal/gpio.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void gpio_init(const gpio_config& config)
{
    ::hephaestus::test::g_gpio_init_calls.push_back({
        static_cast<std::uint8_t>(config.port),
        config.pin,
        static_cast<std::uint8_t>(config.mode),
        static_cast<std::uint8_t>(config.pull),
        static_cast<std::uint8_t>(config.speed),
        static_cast<std::uint8_t>(config.output_type),
        config.alternate_function,
    });
}

void gpio_set(gpio_port port, std::uint8_t pin)
{
    ::hephaestus::test::g_gpio_pin_actions.push_back({
        ::hephaestus::test::gpio_pin_action::type::set,
        static_cast<std::uint8_t>(port),
        pin,
    });
}

void gpio_clear(gpio_port port, std::uint8_t pin)
{
    ::hephaestus::test::g_gpio_pin_actions.push_back({
        ::hephaestus::test::gpio_pin_action::type::clear,
        static_cast<std::uint8_t>(port),
        pin,
    });
}

void gpio_toggle(gpio_port port, std::uint8_t pin)
{
    ::hephaestus::test::g_gpio_pin_actions.push_back({
        ::hephaestus::test::gpio_pin_action::type::toggle,
        static_cast<std::uint8_t>(port),
        pin,
    });
}

bool gpio_read([[maybe_unused]] gpio_port port, [[maybe_unused]] std::uint8_t pin)
{
    return ::hephaestus::test::g_gpio_read_value;
}

void gpio_reset_pin(gpio_port port, std::uint8_t pin)
{
    ::hephaestus::test::g_gpio_pin_actions.push_back({
        ::hephaestus::test::gpio_pin_action::type::reset,
        static_cast<std::uint8_t>(port),
        pin,
    });
}
} // namespace hal
} // namespace hephaestus
