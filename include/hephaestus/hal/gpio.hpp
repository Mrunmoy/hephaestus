// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gpio.hpp
/// @brief GPIO pin configuration and access.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
// ── types ────────────────────────────────────────────────────
/// @brief GPIO port.
enum class gpio_port : std::uint8_t
{
    A = 0, // NOLINT(readability-identifier-naming) -- Elysium ABI
    B,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    C,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    D,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    E,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    F,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    G,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    H,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    I,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    J,     // NOLINT(readability-identifier-naming) -- Elysium ABI
    K      // NOLINT(readability-identifier-naming) -- Elysium ABI
};

/// @brief Pin direction and function.
enum class pin_mode : std::uint8_t
{
    input = 0,
    output,
    alternate_function,
    analog
};

/// @brief Pull-up or pull-down.
enum class pull_mode : std::uint8_t
{
    none = 0,
    up,
    down
};

/// @brief Output slew.
enum class output_speed : std::uint8_t
{
    low = 0,
    medium,
    high,
    very_high
};

/// @brief Push-pull or open-drain.
enum class gpio_output_type : std::uint8_t
{
    push_pull = 0,
    open_drain
};

/// @brief Pin configuration.
struct gpio_config
{
    gpio_port port;
    std::uint8_t pin;
    pin_mode mode;
    pull_mode pull = pull_mode::none;
    output_speed speed = output_speed::low;
    gpio_output_type output_type = gpio_output_type::push_pull;
    std::uint8_t alternate_function = 0;
};

// ── output ───────────────────────────────────────────────────
/// @brief Initialize gpio.
/// @param config Peripheral configuration.
void gpio_init(const gpio_config& config);
/// @brief Set gpio.
/// @param port GPIO port.
/// @param pin Pin number on the port.
void gpio_set(gpio_port port, std::uint8_t pin);
/// @brief Clear gpio.
/// @param port GPIO port.
/// @param pin Pin number on the port.
void gpio_clear(gpio_port port, std::uint8_t pin);
/// @brief Toggle gpio.
/// @param port GPIO port.
/// @param pin Pin number on the port.
void gpio_toggle(gpio_port port, std::uint8_t pin);
/// @brief Return the pin to its reset state.
/// @param port GPIO port.
/// @param pin Pin number on the port.
void gpio_reset_pin(gpio_port port, std::uint8_t pin);
// ── input ────────────────────────────────────────────────────
/// @brief Read gpio.
/// @param port GPIO port.
/// @param pin Pin number on the port.
/// @return True when the pin is high.
[[nodiscard]] bool gpio_read(gpio_port port, std::uint8_t pin);

} // namespace hal
} // namespace hephaestus
