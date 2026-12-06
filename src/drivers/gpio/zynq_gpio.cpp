// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/gpio_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// UG585 B.19 GPIO register offsets.
constexpr std::uint32_t k_mask_data_lsw_base = 0x000U; // + bank*8
constexpr std::uint32_t k_mask_data_msw_base = 0x004U; // + bank*8
constexpr std::uint32_t k_data_ro_base = 0x060U;       // + bank*4
constexpr std::uint32_t k_dirm_base = 0x204U;          // + bank*0x40
constexpr std::uint32_t k_oen_base = 0x208U;           // + bank*0x40
constexpr std::uint32_t k_bank_stride = 0x40U;
} // namespace

const zynq_gpio_descriptor k_zynq7000_mio_gpio_desc{0xE000A000U, 54U, 64U, false};
const zynq_gpio_descriptor k_zynq7000_full_gpio_desc{0xE000A000U, 54U, 64U, true};

zynq_gpio_driver::zynq_gpio_driver(const zynq_gpio_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t zynq_gpio_driver::resolve_pin(hal::gpio_port port, std::uint8_t pin,
                                           std::uint8_t& out_bank, std::uint8_t& out_bit,
                                           std::size_t& out_slot) const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr || port != hal::gpio_port::A)
    {
        return hal::error::k_invalid;
    }

    const std::uint16_t max_pins =
        m_desc->allow_emio ? static_cast<std::uint16_t>(m_desc->mio_count + m_desc->emio_count)
                           : static_cast<std::uint16_t>(m_desc->mio_count);
    if (pin >= max_pins)
    {
        return hal::error::k_invalid;
    }

    if (pin < 32U)
    {
        out_bank = 0U;
        out_bit = pin;
    }
    else if (pin < m_desc->mio_count)
    {
        out_bank = 1U;
        out_bit = static_cast<std::uint8_t>(pin - 32U);
    }
    else
    {
        const std::uint8_t emio = static_cast<std::uint8_t>(pin - m_desc->mio_count);
        if (emio < 32U)
        {
            out_bank = 2U;
            out_bit = emio;
        }
        else
        {
            out_bank = 3U;
            out_bit = static_cast<std::uint8_t>(emio - 32U);
        }
    }

    out_slot = pin;
    return hal::error::k_ok;
}

std::int32_t zynq_gpio_driver::acquire_or_verify_slot(std::size_t slot) noexcept
{
    if (m_ownership == nullptr)
    {
        return hal::error::k_ok;
    }
    if (m_ownership->verify_owner(slot, m_owner_id) == hal::error::k_ok)
    {
        return hal::error::k_ok;
    }
    return m_ownership->acquire(slot, m_owner_id, m_env->domain);
}

std::int32_t zynq_gpio_driver::write_masked_bit(std::uint8_t bank, std::uint8_t bit,
                                                bool value) noexcept
{
    // UG585 B.19 MASK_DATA_{LSW,MSW}: upper 16 bits = ~mask (0 updates target bit),
    // lower 16 bits = data value. Atomic in hardware without RMW race.
    const bool upper = bit >= 16U;
    const std::uint8_t sub_bit = upper ? static_cast<std::uint8_t>(bit - 16U) : bit;
    const std::uint32_t offset = (upper ? k_mask_data_msw_base : k_mask_data_lsw_base) +
                                 static_cast<std::uint32_t>(bank) * 8U;
    const std::uint32_t mask_field = (~(1U << sub_bit) & 0xFFFFU) << 16U;
    const std::uint32_t data_field = value ? (1U << sub_bit) : 0U;

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, offset, mask_field | data_field);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_gpio_driver::configure(const hal::gpio_config& config, bool enable_clock) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(config.port, config.pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    if (enable_clock && m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc =
            m_env->clocks->enable_peripheral(clock_token_gpio(hal::gpio_port::A));
        if (clk_rc != hal::error::k_ok)
        {
            return clk_rc;
        }
    }

    const std::uint32_t mask = 1U << bit;
    const std::uint32_t dirm_off = k_dirm_base + static_cast<std::uint32_t>(bank) * k_bank_stride;
    const std::uint32_t oen_off = k_oen_base + static_cast<std::uint32_t>(bank) * k_bank_stride;

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        if (config.mode == hal::pin_mode::output)
        {
            m_env->bus->set_bits32(m_desc->base, dirm_off, mask);
            m_env->bus->set_bits32(m_desc->base, oen_off, mask);
        }
        else if (config.mode == hal::pin_mode::input)
        {
            m_env->bus->clear_bits32(m_desc->base, oen_off, mask);
            m_env->bus->clear_bits32(m_desc->base, dirm_off, mask);
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_gpio_driver::set(hal::gpio_port port, std::uint8_t pin) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }
    return write_masked_bit(bank, bit, true);
}

std::int32_t zynq_gpio_driver::clear(hal::gpio_port port, std::uint8_t pin) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }
    return write_masked_bit(bank, bit, false);
}

std::int32_t zynq_gpio_driver::toggle(hal::gpio_port port, std::uint8_t pin) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uint32_t ro_off = k_data_ro_base + static_cast<std::uint32_t>(bank) * 4U;
    const core::irq_lock_guard lock(*m_env->irq_guard);
    const std::uint32_t cur = m_env->bus->read32(m_desc->base, ro_off);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    const bool next_high = (cur & (1U << bit)) == 0U;
    return write_masked_bit(bank, bit, next_high);
}

std::int32_t zynq_gpio_driver::read(hal::gpio_port port, std::uint8_t pin, bool& out_high) noexcept
{
    out_high = false;
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    m_env->bus->clear_bus_fault();
    const std::uint32_t ro_off = k_data_ro_base + static_cast<std::uint32_t>(bank) * 4U;
    const std::uint32_t val = m_env->bus->read32(m_desc->base, ro_off);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_high = (val & (1U << bit)) != 0U;
    return hal::error::k_ok;
}

std::int32_t zynq_gpio_driver::reset_pin(hal::gpio_port port, std::uint8_t pin) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::int32_t lease = acquire_or_verify_slot(slot);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uint32_t mask = 1U << bit;
    const std::uint32_t dirm_off = k_dirm_base + static_cast<std::uint32_t>(bank) * k_bank_stride;
    const std::uint32_t oen_off = k_oen_base + static_cast<std::uint32_t>(bank) * k_bank_stride;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(m_desc->base, oen_off, mask);
        m_env->bus->clear_bits32(m_desc->base, dirm_off, mask);
    }
    return write_masked_bit(bank, bit, false);
}

std::int32_t zynq_gpio_driver::release_pin(hal::gpio_port port, std::uint8_t pin) noexcept
{
    std::uint8_t bank = 0U;
    std::uint8_t bit = 0U;
    std::size_t slot = 0U;
    const std::int32_t rc = resolve_pin(port, pin, bank, bit, slot);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (m_ownership == nullptr)
    {
        return hal::error::k_ok;
    }
    return m_ownership->release(slot, m_owner_id);
}

} // namespace hephaestus::drivers
