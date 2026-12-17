// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/exti_driver.hpp"

#include <bit>

namespace hephaestus::drivers
{
namespace
{
// Diagnostic counters saturate instead of wrapping, so a large count never reads as small.
void saturating_add(std::uint32_t& counter, std::uint32_t amount) noexcept
{
    counter = (amount > 0xFFFFFFFFU - counter) ? 0xFFFFFFFFU : counter + amount;
}

// RM0385 §11.9.7 EXTI register map.
constexpr std::uint32_t k_exti_imr = 0x00U;
constexpr std::uint32_t k_exti_emr = 0x04U;
constexpr std::uint32_t k_exti_rtsr = 0x08U;
constexpr std::uint32_t k_exti_ftsr = 0x0CU;
constexpr std::uint32_t k_exti_swier = 0x10U;
constexpr std::uint32_t k_exti_pr = 0x14U;

constexpr std::uint32_t k_exticr_field_bits = 4U;
constexpr std::uint32_t k_exticr_field_mask = 0xFU;
constexpr std::uint8_t k_exticr_lines_per_reg = 4U;

[[nodiscard]] constexpr std::uint32_t line_bit(std::uint8_t line) noexcept
{
    return 1U << line;
}

[[nodiscard]] constexpr bool edge_valid(exti_edge edge) noexcept
{
    return edge == exti_edge::rising || edge == exti_edge::falling || edge == exti_edge::both;
}

[[nodiscard]] constexpr bool has_rising(exti_edge edge) noexcept
{
    return (static_cast<std::uint8_t>(edge) & static_cast<std::uint8_t>(exti_edge::rising)) != 0U;
}

[[nodiscard]] constexpr bool has_falling(exti_edge edge) noexcept
{
    return (static_cast<std::uint8_t>(edge) & static_cast<std::uint8_t>(exti_edge::falling)) != 0U;
}

// RM0385 §10.1.2 Table 44 (STM32F74x/75x vector table). Lines 0..4 have their own vectors, 5..9
// share EXTI9_5 and 10..15 share EXTI15_10. Internal lines 16..22 reach the NVIC through the PVD,
// RTC_Alarm, OTG_FS_WKUP, ETH_WKUP, OTG_HS_WKUP, TAMP_STAMP and RTC_WKUP vectors. The table
// lists LPTIM1 (IRQ 93) as "LP Timer1 global interrupt" without saying it passes through
// EXTI line 23, so line 23 is left event-only.
constexpr std::uint32_t k_f746_exti9_5_irq = 23U;
constexpr std::uint32_t k_f746_exti15_10_irq = 40U;
} // namespace

const stm32_exti_descriptor k_stm32f746_exti_desc{
    0x40013C00U,
    0x40013800U,
    {0x08U, 0x0CU, 0x10U, 0x14U}, // RM0385 §7.2.3..§7.2.6 SYSCFG_EXTICR1..4
    make_clock_token(clock_domain_id::syscfg),
    24U, // RM0385 §11.1: up to 24 lines
    11U, // RM0385 §7.2.3: EXTICR encodes PA..PK (0000..1010)
    0x80U,
    {6U,
     7U,
     8U,
     9U,
     10U,
     k_f746_exti9_5_irq,
     k_f746_exti9_5_irq,
     k_f746_exti9_5_irq,
     k_f746_exti9_5_irq,
     k_f746_exti9_5_irq,
     k_f746_exti15_10_irq,
     k_f746_exti15_10_irq,
     k_f746_exti15_10_irq,
     k_f746_exti15_10_irq,
     k_f746_exti15_10_irq,
     k_f746_exti15_10_irq,
     1U,  // 16 PVD
     41U, // 17 RTC_Alarm
     42U, // 18 OTG_FS_WKUP
     62U, // 19 ETH_WKUP
     76U, // 20 OTG_HS_WKUP
     2U,  // 21 TAMP_STAMP
     3U,  // 22 RTC_WKUP
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq,
     k_exti_no_irq}};

stm32_exti_driver::stm32_exti_driver(const stm32_exti_descriptor& desc, core::environment& env,
                                     core::ownership_registry* ownership,
                                     std::size_t lease_slot_base, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot_base(lease_slot_base)
    , m_owner_id(owner_id)
{
}

bool stm32_exti_driver::environment_ready() const noexcept
{
    return m_desc != nullptr && m_env != nullptr && m_env->bus != nullptr &&
           m_env->irq_guard != nullptr && m_desc->line_count != 0U &&
           m_desc->line_count <= k_exti_max_lines;
}

bool stm32_exti_driver::line_valid(std::uint8_t line) const noexcept
{
    return line < m_desc->line_count;
}

std::int32_t stm32_exti_driver::init() noexcept
{
    if (!environment_ready() || m_desc->port_count == 0U ||
        m_desc->port_count > (k_exticr_field_mask + 1U))
    {
        return hal::error::k_invalid;
    }
    if (m_initialized)
    {
        return hal::error::k_ok;
    }
    if (m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(m_desc->syscfg_clock_token);
        if (clk_rc != hal::error::k_ok)
        {
            return clk_rc;
        }
    }
    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_exti_driver::deinit() noexcept
{
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }

    std::int32_t rc = hal::error::k_ok;
    for (std::uint8_t line = 0U; line < m_desc->line_count; ++line)
    {
        if (!m_lines[line].active)
        {
            continue;
        }
        const std::int32_t line_rc = disable_line(line);
        if (rc == hal::error::k_ok)
        {
            rc = line_rc;
        }
    }

    if (m_initialized && m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->disable_peripheral(m_desc->syscfg_clock_token);
        if (rc == hal::error::k_ok)
        {
            rc = clk_rc;
        }
    }
    m_initialized = false;
    return rc;
}

bool stm32_exti_driver::is_initialized() const noexcept
{
    return m_initialized;
}

std::int32_t stm32_exti_driver::acquire_line(std::uint8_t line) noexcept
{
    if (m_ownership == nullptr)
    {
        return hal::error::k_ok;
    }
    const std::int32_t rc =
        m_ownership->acquire(m_lease_slot_base + line, m_owner_id, m_env->domain);
    if (rc == hal::error::k_ok)
    {
        m_lines[line].leased = true;
    }
    return rc;
}

std::int32_t stm32_exti_driver::release_line(std::uint8_t line) noexcept
{
    if (m_ownership == nullptr || !m_lines[line].leased)
    {
        return hal::error::k_ok;
    }
    m_lines[line].leased = false;
    return m_ownership->release(m_lease_slot_base + line, m_owner_id);
}

bool stm32_exti_driver::irq_group_armed(std::uint32_t irq, std::uint8_t except_line) const noexcept
{
    std::uint32_t others = m_interrupt_mask & ~line_bit(except_line);
    while (others != 0U)
    {
        const auto line = static_cast<std::uint8_t>(std::countr_zero(others));
        others &= others - 1U;
        if (m_desc->line_irq[line] == irq)
        {
            return true;
        }
    }
    return false;
}

void stm32_exti_driver::clear_pending_if_set(std::uint32_t mask) noexcept
{
    // RM0385 §11.9.6: PR is rc_w1. Write only bits observed pending so a line that is not
    // pending is never written, and never read-modify-write PR (that would clear every line).
    const std::uint32_t set = m_env->bus->read32(m_desc->exti_base, k_exti_pr) & mask;
    if (set != 0U)
    {
        m_env->bus->write32(m_desc->exti_base, k_exti_pr, set);
    }
}

std::int32_t stm32_exti_driver::configure_gpio_line(hal::gpio_port port, std::uint8_t pin,
                                                    exti_edge edge, exti_edge_callback on_edge,
                                                    void* arg) noexcept
{
    if (!environment_ready() || pin >= k_exti_gpio_lines || !line_valid(pin) ||
        static_cast<std::uint8_t>(port) >= m_desc->port_count || on_edge == nullptr)
    {
        return hal::error::k_invalid;
    }
    return arm_line(pin, edge, exti_mode::interrupt, on_edge, arg, true,
                    static_cast<std::uint8_t>(port));
}

std::int32_t stm32_exti_driver::configure_internal_line(std::uint8_t line, exti_edge edge,
                                                        exti_mode mode, exti_edge_callback on_edge,
                                                        void* arg) noexcept
{
    if (!environment_ready() || line < k_exti_gpio_lines || !line_valid(line))
    {
        return hal::error::k_invalid;
    }
    if (mode == exti_mode::interrupt && on_edge == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (mode == exti_mode::event && on_edge != nullptr)
    {
        return hal::error::k_invalid;
    }
    if (mode != exti_mode::interrupt && mode != exti_mode::event)
    {
        return hal::error::k_invalid;
    }
    if (mode == exti_mode::interrupt && m_desc->line_irq[line] == k_exti_no_irq)
    {
        return hal::error::k_no_sys;
    }
    return arm_line(line, edge, mode, on_edge, arg, false, 0U);
}

std::int32_t stm32_exti_driver::arm_line(std::uint8_t line, exti_edge edge, exti_mode mode,
                                         exti_edge_callback on_edge, void* arg, bool route_gpio,
                                         std::uint8_t port) noexcept
{
    if (!m_initialized || !edge_valid(edge))
    {
        return hal::error::k_invalid;
    }

    line_state& state = m_lines[line];
    const bool reconfigure = state.active;
    if (reconfigure && route_gpio && state.port != port)
    {
        return hal::error::k_busy;
    }
    if (!reconfigure)
    {
        const std::int32_t lease_rc = acquire_line(line);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
    }

    const bool was_interrupt = reconfigure && state.mode == exti_mode::interrupt;
    const std::uint32_t bit = line_bit(line);
    const std::uint32_t irq = m_desc->line_irq[line];
    core::mmio_bus& bus = *m_env->bus;
    const std::uintptr_t exti = m_desc->exti_base;

    bus.clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        // RM0385 §11.5: mask the line while its source and edges change. §11.9.3 notes a
        // rising edge during the RTSR write sets PR, so stale pending is cleared after the
        // edges are programmed and before the line is unmasked.
        bus.clear_bits32(exti, k_exti_imr, bit);
        bus.clear_bits32(exti, k_exti_emr, bit);
        if (route_gpio)
        {
            const std::uint32_t shift = (line % k_exticr_lines_per_reg) * k_exticr_field_bits;
            bus.modify32(m_desc->syscfg_base, m_desc->exticr_offsets[line / k_exticr_lines_per_reg],
                         k_exticr_field_mask << shift, static_cast<std::uint32_t>(port) << shift);
        }
        bus.modify32(exti, k_exti_rtsr, bit, has_rising(edge) ? bit : 0U);
        bus.modify32(exti, k_exti_ftsr, bit, has_falling(edge) ? bit : 0U);
        clear_pending_if_set(bit);

        state.on_edge = on_edge;
        state.arg = arg;
        state.port = port;
        state.mode = mode;
        state.active = true;
        if (mode == exti_mode::interrupt)
        {
            m_interrupt_mask |= bit;
            bus.set_bits32(exti, k_exti_imr, bit);
        }
        else
        {
            m_interrupt_mask &= ~bit;
            bus.set_bits32(exti, k_exti_emr, bit);
        }
    }

    if (bus.had_bus_fault())
    {
        {
            const core::irq_lock_guard lock(*m_env->irq_guard);
            m_interrupt_mask &= ~bit;
            state.active = false;
            state.on_edge = nullptr;
            state.arg = nullptr;
        }
        bus.clear_bits32(exti, k_exti_imr, bit);
        bus.clear_bits32(exti, k_exti_emr, bit);
        if (was_interrupt && m_env->irqs != nullptr && !irq_group_armed(irq, line))
        {
            m_env->irqs->disable_line(irq);
        }
        const std::int32_t rel = release_line(line);
        return (rel == hal::error::k_ok) ? hal::error::k_io : rel;
    }

    if (m_env->irqs != nullptr)
    {
        const bool group_armed = irq_group_armed(irq, line);
        if (mode == exti_mode::interrupt && !was_interrupt && !group_armed)
        {
            m_env->irqs->enable_line(irq, m_desc->irq_priority);
        }
        else if (mode == exti_mode::event && was_interrupt && !group_armed)
        {
            m_env->irqs->disable_line(irq);
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_exti_driver::disable_line(std::uint8_t line) noexcept
{
    if (!environment_ready() || !line_valid(line))
    {
        return hal::error::k_invalid;
    }
    line_state& state = m_lines[line];
    if (!state.active)
    {
        return hal::error::k_no_entry;
    }

    const std::uint32_t bit = line_bit(line);
    const bool was_interrupt = state.mode == exti_mode::interrupt;
    core::mmio_bus& bus = *m_env->bus;
    const std::uintptr_t exti = m_desc->exti_base;

    bus.clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        bus.clear_bits32(exti, k_exti_imr, bit);
        bus.clear_bits32(exti, k_exti_emr, bit);
        bus.clear_bits32(exti, k_exti_rtsr, bit);
        bus.clear_bits32(exti, k_exti_ftsr, bit);
        clear_pending_if_set(bit);
        m_interrupt_mask &= ~bit;
        state.active = false;
        state.on_edge = nullptr;
        state.arg = nullptr;
    }
    std::int32_t rc = bus.had_bus_fault() ? hal::error::k_io : hal::error::k_ok;

    const std::uint32_t irq = m_desc->line_irq[line];
    if (was_interrupt && m_env->irqs != nullptr && !irq_group_armed(irq, line))
    {
        m_env->irqs->disable_line(irq);
    }

    const std::int32_t rel = release_line(line);
    if (rc == hal::error::k_ok)
    {
        rc = rel;
    }
    return rc;
}

std::int32_t stm32_exti_driver::software_trigger(std::uint8_t line) noexcept
{
    if (!environment_ready() || !line_valid(line))
    {
        return hal::error::k_invalid;
    }
    if (!m_lines[line].active)
    {
        return hal::error::k_perm;
    }
    m_env->bus->clear_bus_fault();
    // RM0385 §11.9.5: writing 1 sets PR when IMR is set; zeros have no effect, so a plain write
    // avoids re-triggering other lines whose SWIER bit is still set.
    m_env->bus->write32(m_desc->exti_base, k_exti_swier, line_bit(line));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_exti_driver::pending(std::uint8_t line, bool& out_pending) noexcept
{
    out_pending = false;
    if (!environment_ready() || !line_valid(line))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t pr = m_env->bus->read32(m_desc->exti_base, k_exti_pr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_pending = (pr & line_bit(line)) != 0U;
    return hal::error::k_ok;
}

std::int32_t stm32_exti_driver::clear_pending(std::uint8_t line) noexcept
{
    if (!environment_ready() || !line_valid(line))
    {
        return hal::error::k_invalid;
    }
    if (!m_lines[line].active)
    {
        return hal::error::k_perm;
    }
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        clear_pending_if_set(line_bit(line));
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_exti_driver::handle_irq_line(std::uint8_t line) noexcept
{
    return handle_irq_group(line, line);
}

std::int32_t stm32_exti_driver::handle_irq_group(std::uint8_t first_line,
                                                 std::uint8_t last_line) noexcept
{
    if (!environment_ready() || first_line > last_line || !line_valid(last_line))
    {
        return hal::error::k_invalid;
    }

    const std::uint64_t upto = (std::uint64_t{1U} << (last_line + 1U)) - 1U;
    const std::uint64_t below = (std::uint64_t{1U} << first_line) - 1U;
    const auto group_mask = static_cast<std::uint32_t>(upto & ~below);

    std::array<exti_edge_callback, k_exti_max_lines> callbacks{};
    std::array<void*, k_exti_max_lines> args{};
    std::uint32_t handled = 0U;
    core::mmio_bus& bus = *m_env->bus;

    bus.clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        const std::uint32_t pr = bus.read32(m_desc->exti_base, k_exti_pr);
        const std::uint32_t imr = bus.read32(m_desc->exti_base, k_exti_imr);
        if (bus.had_bus_fault())
        {
            return hal::error::k_io;
        }
        const std::uint32_t armed = pr & imr & group_mask;
        handled = armed & m_interrupt_mask;
        saturating_add(m_stats.unowned_pending,
                       static_cast<std::uint32_t>(std::popcount(armed & ~m_interrupt_mask)));
        if (handled == 0U)
        {
            saturating_add(m_stats.spurious_irqs, 1U);
            return hal::error::k_no_data;
        }

        // RM0385 §11.9.6: rc_w1, so writing only the handled bits leaves every other pending
        // line (other groups, other owners, edges arriving now) untouched.
        bus.write32(m_desc->exti_base, k_exti_pr, handled);

        std::uint32_t walk = handled;
        while (walk != 0U)
        {
            const auto line = static_cast<std::uint8_t>(std::countr_zero(walk));
            walk &= walk - 1U;
            callbacks[line] = m_lines[line].on_edge;
            args[line] = m_lines[line].arg;
        }
        saturating_add(m_stats.dispatched_edges,
                       static_cast<std::uint32_t>(std::popcount(handled)));
    }
    const bool faulted = bus.had_bus_fault();

    // Callbacks run outside the critical section so they may call disable_line().
    std::uint32_t walk = handled;
    while (walk != 0U)
    {
        const auto line = static_cast<std::uint8_t>(std::countr_zero(walk));
        walk &= walk - 1U;
        if (callbacks[line] != nullptr)
        {
            callbacks[line](args[line], line);
        }
    }
    return faulted ? hal::error::k_io : hal::error::k_ok;
}

const exti_diagnostics& stm32_exti_driver::diagnostics() const noexcept
{
    return m_stats;
}

} // namespace hephaestus::drivers
