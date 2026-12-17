// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/gpio_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// Register offsets (RM0033 §7.4, RM0090 §8.4, RM0433 §11.4).
constexpr std::uint32_t k_moder = 0x00U;
constexpr std::uint32_t k_otyper = 0x04U;
constexpr std::uint32_t k_ospeedr = 0x08U;
constexpr std::uint32_t k_pupdr = 0x0CU;
constexpr std::uint32_t k_idr = 0x10U;
constexpr std::uint32_t k_odr = 0x14U;
constexpr std::uint32_t k_bsrr = 0x18U;
constexpr std::uint32_t k_afrl = 0x20U;
constexpr std::uint32_t k_afrh = 0x24U;

constexpr std::uint8_t k_pins_per_port = 16U;
constexpr std::uint8_t k_max_af = 16U;
} // namespace

const stm32_gpio_descriptor k_stm32f207_gpio_desc{0x40020000U, 0x400U, 9U};
const stm32_gpio_descriptor k_stm32f407_gpio_desc{0x40020000U, 0x400U, 9U};
// RM0385 §2.2.2: GPIOA..GPIOK on AHB1 at 0x40020000, 0x400 apart.
const stm32_gpio_descriptor k_stm32f746_gpio_desc{0x40020000U, 0x400U, 11U};
const stm32_gpio_descriptor k_stm32h743_gpio_desc{0x58020000U, 0x400U, 11U};

stm32_gpio_driver::stm32_gpio_driver(const stm32_gpio_descriptor& desc, core::environment& env,
                                     core::ownership_registry* ownership,
                                     std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_gpio_driver::validate_port_pin(hal::gpio_port port,
                                                  std::uint8_t pin) const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (static_cast<std::uint8_t>(port) >= m_desc->port_count || pin >= k_pins_per_port)
    {
        return hal::error::k_invalid;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::acquire_or_verify_pin(hal::gpio_port port,
                                                      std::uint8_t pin) noexcept
{
    if (m_ownership == nullptr)
    {
        return hal::error::k_ok;
    }
    const std::size_t slot =
        static_cast<std::size_t>(static_cast<std::uint8_t>(port)) * k_pins_per_port + pin;
    if (m_ownership->verify_owner(slot, m_owner_id) == hal::error::k_ok)
    {
        return hal::error::k_ok;
    }
    return m_ownership->acquire(slot, m_owner_id, m_env->domain);
}

std::uintptr_t stm32_gpio_driver::port_base(hal::gpio_port port) const noexcept
{
    return m_desc->base +
           static_cast<std::uintptr_t>(static_cast<std::uint8_t>(port)) * m_desc->port_stride;
}

std::int32_t stm32_gpio_driver::configure(const hal::gpio_config& config,
                                          bool enable_clock) noexcept
{
    const std::int32_t valid = validate_port_pin(config.port, config.pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    if (config.alternate_function >= k_max_af ||
        static_cast<std::uint8_t>(config.mode) > static_cast<std::uint8_t>(hal::pin_mode::analog) ||
        static_cast<std::uint8_t>(config.pull) > static_cast<std::uint8_t>(hal::pull_mode::down) ||
        static_cast<std::uint8_t>(config.speed) >
            static_cast<std::uint8_t>(hal::output_speed::very_high) ||
        static_cast<std::uint8_t>(config.output_type) >
            static_cast<std::uint8_t>(hal::gpio_output_type::open_drain))
    {
        return hal::error::k_invalid;
    }

    const std::int32_t lease = acquire_or_verify_pin(config.port, config.pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    if (enable_clock && m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clock_token_gpio(config.port));
        if (clk_rc != hal::error::k_ok)
        {
            return clk_rc;
        }
    }

    const std::uintptr_t base = port_base(config.port);
    const std::uint32_t two_bit_shift = static_cast<std::uint32_t>(config.pin) * 2U;
    const std::uint32_t one_bit_mask = 1U << config.pin;
    const std::uint32_t afr_offset = (config.pin < 8U) ? k_afrl : k_afrh;
    const std::uint32_t afr_shift = static_cast<std::uint32_t>(config.pin & 7U) * 4U;

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->modify32(base, k_moder, 0x3U << two_bit_shift,
                             static_cast<std::uint32_t>(config.mode) << two_bit_shift);

        const std::uint32_t otype_val =
            (config.output_type == hal::gpio_output_type::open_drain) ? one_bit_mask : 0U;
        m_env->bus->modify32(base, k_otyper, one_bit_mask, otype_val);

        m_env->bus->modify32(base, k_ospeedr, 0x3U << two_bit_shift,
                             static_cast<std::uint32_t>(config.speed) << two_bit_shift);
        m_env->bus->modify32(base, k_pupdr, 0x3U << two_bit_shift,
                             static_cast<std::uint32_t>(config.pull) << two_bit_shift);

        if (config.mode == hal::pin_mode::alternate_function)
        {
            m_env->bus->modify32(base, afr_offset, 0xFU << afr_shift,
                                 static_cast<std::uint32_t>(config.alternate_function)
                                     << afr_shift);
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::set(hal::gpio_port port, std::uint8_t pin) noexcept
{
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    const std::int32_t lease = acquire_or_verify_pin(port, pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(port_base(port), k_bsrr, 1U << pin);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::clear(hal::gpio_port port, std::uint8_t pin) noexcept
{
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    const std::int32_t lease = acquire_or_verify_pin(port, pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(port_base(port), k_bsrr, 1U << (static_cast<std::uint32_t>(pin) + 16U));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::toggle(hal::gpio_port port, std::uint8_t pin) noexcept
{
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    const std::int32_t lease = acquire_or_verify_pin(port, pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uintptr_t base = port_base(port);
    const std::uint32_t mask = 1U << pin;
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        const std::uint32_t odr = m_env->bus->read32(base, k_odr);
        const std::uint32_t bsrr_val =
            ((odr & mask) != 0U) ? (1U << (static_cast<std::uint32_t>(pin) + 16U)) : mask;
        m_env->bus->write32(base, k_bsrr, bsrr_val);
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::read(hal::gpio_port port, std::uint8_t pin, bool& out_high) noexcept
{
    out_high = false;
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    const std::int32_t lease = acquire_or_verify_pin(port, pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    m_env->bus->clear_bus_fault();
    const std::uint32_t idr = m_env->bus->read32(port_base(port), k_idr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_high = (idr & (1U << pin)) != 0U;
    return hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::reset_pin(hal::gpio_port port, std::uint8_t pin) noexcept
{
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    const std::int32_t lease = acquire_or_verify_pin(port, pin);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uintptr_t base = port_base(port);
    const std::uint32_t two_bit_shift = static_cast<std::uint32_t>(pin) * 2U;
    const std::uint32_t one_bit_mask = 1U << pin;
    const std::uint32_t afr_offset = (pin < 8U) ? k_afrl : k_afrh;
    const std::uint32_t afr_shift = static_cast<std::uint32_t>(pin & 7U) * 4U;

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(base, k_moder, 0x3U << two_bit_shift);
        m_env->bus->clear_bits32(base, k_otyper, one_bit_mask);
        m_env->bus->clear_bits32(base, k_ospeedr, 0x3U << two_bit_shift);
        m_env->bus->clear_bits32(base, k_pupdr, 0x3U << two_bit_shift);
        m_env->bus->clear_bits32(base, afr_offset, 0xFU << afr_shift);
        m_env->bus->write32(base, k_bsrr, 1U << (static_cast<std::uint32_t>(pin) + 16U));
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_gpio_driver::release_pin(hal::gpio_port port, std::uint8_t pin) noexcept
{
    const std::int32_t valid = validate_port_pin(port, pin);
    if (valid != hal::error::k_ok)
    {
        return valid;
    }
    if (m_ownership == nullptr)
    {
        return hal::error::k_ok;
    }
    const std::size_t slot =
        static_cast<std::size_t>(static_cast<std::uint8_t>(port)) * k_pins_per_port + pin;
    return m_ownership->release(slot, m_owner_id);
}

} // namespace hephaestus::drivers
