// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/gpio.hpp"

#include "hephaestus/drivers/gpio_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_gpio_driver s_gpio{hephaestus::drivers::k_stm32f207_gpio_desc,
                                              hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_gpio_driver>);
} // namespace

namespace hephaestus
{
namespace hal
{

void gpio_init(const gpio_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_gpio.configure(config, false);
}

void gpio_set(gpio_port port, std::uint8_t pin)
{
    [[maybe_unused]] const std::int32_t rc = s_gpio.set(port, pin);
}

void gpio_clear(gpio_port port, std::uint8_t pin)
{
    [[maybe_unused]] const std::int32_t rc = s_gpio.clear(port, pin);
}

void gpio_toggle(gpio_port port, std::uint8_t pin)
{
    [[maybe_unused]] const std::int32_t rc = s_gpio.toggle(port, pin);
}

bool gpio_read(gpio_port port, std::uint8_t pin)
{
    bool high = false;
    [[maybe_unused]] const std::int32_t rc = s_gpio.read(port, pin, high);
    return high;
}

void gpio_reset_pin(gpio_port port, std::uint8_t pin)
{
    [[maybe_unused]] const std::int32_t rc = s_gpio.reset_pin(port, pin);
}

} // namespace hal

namespace soc
{
drivers::stm32_gpio_driver& gpio_driver() noexcept
{
    return s_gpio;
}
} // namespace soc
} // namespace hephaestus
