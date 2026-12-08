// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/uart_driver.hpp"

#include <cstring>

namespace hephaestus::drivers
{

const cadence_uart_descriptor k_zynq7000_uart_desc{{{
    {0xE0000000U, 59U},
    {0xE0001000U, 82U},
}}};

cadence_uart::cadence_uart(const cadence_uart_descriptor& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::uint8_t cadence_uart::instance_index(hal::uart_id id) noexcept
{
    switch (id)
    {
        case hal::uart_id::uart0:
        case hal::uart_id::usart1: return 0U;
        default: return 1U;
    }
}

std::int32_t cadence_uart::init(const hal::uart_config& config, std::uint32_t ref_clk_hz) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }

    const std::uint8_t inst = instance_index(config.id);
    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(inst, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(inst, m_owner_id, m_env->domain);
            if (acq != hal::error::k_ok)
            {
                return acq;
            }
            acquired_now = true;
        }
    }

    const std::uint32_t clk_token = clock_token_uart(config.id);
    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(inst, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    const std::uint32_t effective_ref =
        (ref_clk_hz > 0U) ? ref_clk_hz : m_env->clocks->peripheral_clock_hz(clk_token);

    const std::int32_t cfg_rc = detail::cadence_uart_configure(
        *m_env->bus, m_desc->ports[inst].base, config, effective_ref, m_ports[inst]);
    if (cfg_rc != hal::error::k_ok && acquired_now && m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(inst, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return cfg_rc;
}

std::int32_t cadence_uart::deinit(hal::uart_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::uint8_t inst = instance_index(id);
    if (m_ownership != nullptr && m_ownership->verify_owner(inst, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    [[maybe_unused]] const std::int32_t dis_rc = rx_interrupt_disable(id);
    const std::uintptr_t base = m_desc->ports[inst].base;
    m_env->bus->write32(base, detail::k_cadence_uart_cr,
                        detail::k_cadence_cr_tx_dis | detail::k_cadence_cr_rx_dis);
    m_ports[inst].initialized = false;
    m_ports[inst].rx_ring.reset();
    m_ports[inst].tx_ring.reset();
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(inst, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_uart::put_char(hal::uart_id id, char c, bool caller_irqs_masked,
                                    std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    return write(id, &c, 1U, caller_irqs_masked, timeout_us, max_polls);
}

std::int32_t cadence_uart::write(hal::uart_id id, const char* data, std::size_t length,
                                 bool caller_irqs_masked, std::uint64_t timeout_us,
                                 std::uint32_t max_polls) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::uint8_t inst = instance_index(id);
    return detail::cadence_uart_write(*m_env->bus, *m_env->irq_guard, *m_env->irqs, *m_env->clock,
                                      m_desc->ports[inst].base, m_desc->ports[inst].gic_id,
                                      m_ports[inst], data, length, caller_irqs_masked, timeout_us,
                                      max_polls);
}

std::int32_t cadence_uart::write_string(hal::uart_id id, const char* str, bool caller_irqs_masked,
                                        std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    if (str == nullptr)
    {
        return hal::error::k_invalid;
    }
    return write(id, str, std::strlen(str), caller_irqs_masked, timeout_us, max_polls);
}

std::int32_t cadence_uart::get_char(hal::uart_id id, char& out, std::uint64_t timeout_us,
                                    std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::uint8_t inst = instance_index(id);
    return detail::cadence_uart_get_char(*m_env->bus, *m_env->clock, m_desc->ports[inst].base,
                                         m_ports[inst], out, timeout_us, max_polls);
}

bool cadence_uart::try_get_char(hal::uart_id id, char* out) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return false;
    }
    const std::uint8_t inst = instance_index(id);
    return detail::cadence_uart_try_get_char(*m_env->bus, m_desc->ports[inst].base, m_ports[inst],
                                             out);
}

std::int32_t cadence_uart::rx_interrupt_enable(hal::uart_id id, hal::uart_rx_notify_fn notify_fn,
                                               void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::uint8_t inst = instance_index(id);
    detail::cadence_uart_rx_interrupt_enable(*m_env->bus, *m_env->irq_guard, *m_env->irqs,
                                             m_desc->ports[inst].base, m_desc->ports[inst].gic_id,
                                             m_ports[inst], notify_fn, arg);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t cadence_uart::rx_interrupt_disable(hal::uart_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::uint8_t inst = instance_index(id);
    detail::cadence_uart_rx_interrupt_disable(*m_env->bus, *m_env->irq_guard, *m_env->irqs,
                                              m_desc->ports[inst].base, m_desc->ports[inst].gic_id,
                                              m_ports[inst]);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::uint8_t cadence_uart::rx_buffer_count(hal::uart_id id) const noexcept
{
    return static_cast<std::uint8_t>(m_ports[instance_index(id)].rx_ring.size());
}

std::uint32_t cadence_uart::rx_dropped_count(hal::uart_id id) const noexcept
{
    return m_ports[instance_index(id)].rx_ring.dropped_count();
}

std::uint32_t cadence_uart::tx_dropped_count(hal::uart_id id) const noexcept
{
    return m_ports[instance_index(id)].tx_ring.dropped_count();
}

std::uint32_t cadence_uart::rx_overrun_count(hal::uart_id id) const noexcept
{
    return m_ports[instance_index(id)].rx_overrun_count;
}

bool cadence_uart::handle_irq_by_gic_id(std::uint32_t gic_id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return false;
    }
    for (std::uint8_t inst = 0U; inst < 2U; ++inst)
    {
        if (m_desc->ports[inst].gic_id == gic_id)
        {
            return detail::cadence_uart_handle_irq(*m_env->bus, *m_env->irqs,
                                                   m_desc->ports[inst].base, gic_id, m_ports[inst]);
        }
    }
    return false;
}

} // namespace hephaestus::drivers
