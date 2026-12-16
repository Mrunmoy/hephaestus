// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/wwdg_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0385 §28.5.4 register map.
constexpr std::uint32_t k_wwdg_cr = 0x00U;
constexpr std::uint32_t k_wwdg_cfr = 0x04U;
constexpr std::uint32_t k_wwdg_sr = 0x08U;

constexpr std::uint32_t k_cr_wdga = 1U << 7U;
constexpr std::uint32_t k_counter_mask = 0x7FU;
constexpr std::uint32_t k_cfr_wdgtb_shift = 7U;
constexpr std::uint32_t k_cfr_ewi = 1U << 9U;
constexpr std::uint32_t k_sr_ewif = 1U << 0U;

constexpr std::uint64_t k_us_per_s = 1000000U;
constexpr std::uint64_t k_wwdg_divider = 4096U;
constexpr std::uint64_t k_counter_ticks = 64U; // T[5:0] + 1 spans 1..64

[[nodiscard]] constexpr std::uint64_t cycles_per_tick(std::uint32_t prescaler_log2) noexcept
{
    return k_wwdg_divider << prescaler_log2;
}

// floor(us * pclk / (cycles * 1e6)). us and pclk are both 32-bit, so the product fits in 64.
[[nodiscard]] constexpr std::uint64_t ticks_in(std::uint32_t us, std::uint32_t pclk_hz,
                                               std::uint64_t cycles) noexcept
{
    return (static_cast<std::uint64_t>(us) * pclk_hz) / (cycles * k_us_per_s);
}

[[nodiscard]] constexpr std::uint32_t us_of(std::uint64_t ticks, std::uint32_t pclk_hz,
                                            std::uint64_t cycles) noexcept
{
    return static_cast<std::uint32_t>((ticks * cycles * k_us_per_s) / pclk_hz);
}

} // namespace

const stm32_wwdg_descriptor k_stm32f746_wwdg_desc{
    0x40002C00U, make_clock_token(clock_domain_id::wwdg), 0U, 0x00U};

stm32_wwdg_driver::stm32_wwdg_driver(const stm32_wwdg_descriptor& desc, core::environment& env,
                                     core::ownership_registry* ownership, std::size_t lease_slot,
                                     std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

// ── Timing ───────────────────────────────────────────────────

std::int32_t stm32_wwdg_driver::compute_config(std::uint32_t pclk1_hz, std::uint32_t timeout_us,
                                               std::uint32_t window_us, wwdg_config& out) noexcept
{
    out = wwdg_config{};
    if (pclk1_hz == 0U || timeout_us == 0U)
    {
        return hal::error::k_invalid;
    }

    // RM0385 §28.3.4: tWWDG = tPCLK1 x 4096 x 2^WDGTB x (T[5:0] + 1).
    std::uint32_t prescaler = 0U;
    std::uint64_t ticks = 0U;
    bool found = false;
    for (; prescaler <= k_prescaler_log2_max; ++prescaler)
    {
        ticks = ticks_in(timeout_us, pclk1_hz, cycles_per_tick(prescaler));
        if (ticks <= k_counter_ticks)
        {
            found = true;
            break;
        }
    }
    if (!found || ticks == 0U)
    {
        return hal::error::k_invalid;
    }

    const std::uint64_t cycles = cycles_per_tick(prescaler);
    const std::uint32_t counter = k_counter_min + static_cast<std::uint32_t>(ticks - 1U);

    std::uint32_t window = k_counter_max;
    std::uint64_t closed_ticks = 0U;
    if (window_us != 0U)
    {
        if (window_us >= timeout_us)
        {
            return hal::error::k_invalid;
        }
        closed_ticks = ticks_in(window_us, pclk1_hz, cycles);
        // W must stay >= 0x40, otherwise the window never opens before T6 clears.
        if (closed_ticks >= ticks)
        {
            return hal::error::k_invalid;
        }
        window = counter - static_cast<std::uint32_t>(closed_ticks);
    }

    out.prescaler_log2 = static_cast<std::uint8_t>(prescaler);
    out.counter = static_cast<std::uint8_t>(counter);
    out.window = static_cast<std::uint8_t>(window);
    out.timeout_us = us_of(ticks, pclk1_hz, cycles);
    out.window_us = us_of(closed_ticks, pclk1_hz, cycles);
    out.tick_us = us_of(1U, pclk1_hz, cycles);
    return hal::error::k_ok;
}

// ── Helpers ──────────────────────────────────────────────────

bool stm32_wwdg_driver::env_ok() const noexcept
{
    return m_desc != nullptr && m_env != nullptr && m_env->bus != nullptr &&
           m_env->irq_guard != nullptr;
}

std::uint32_t stm32_wwdg_driver::cfr_value(const wwdg_config& config) const noexcept
{
    std::uint32_t cfr = (static_cast<std::uint32_t>(config.prescaler_log2) << k_cfr_wdgtb_shift) |
                        (config.window & k_counter_mask);
    if (config.early_wakeup)
    {
        cfr |= k_cfr_ewi;
    }
    return cfr;
}

std::int32_t stm32_wwdg_driver::release_resources() noexcept
{
    std::int32_t rc = hal::error::k_ok;
    if (m_clock_enabled)
    {
        m_clock_enabled = false;
        if (m_env->clocks != nullptr)
        {
            rc = m_env->clocks->disable_peripheral(m_desc->clock_token);
        }
    }
    if (m_ownership != nullptr && m_owns_lease)
    {
        m_owns_lease = false;
        const std::int32_t rel_rc = m_ownership->release(m_lease_slot, m_owner_id);
        if (rc == hal::error::k_ok)
        {
            rc = rel_rc;
        }
    }
    return rc;
}

// ── Lifecycle ────────────────────────────────────────────────

std::int32_t stm32_wwdg_driver::start(const wwdg_config& config) noexcept
{
    if (!env_ok())
    {
        return hal::error::k_invalid;
    }
    if (m_started)
    {
        return hal::error::k_busy;
    }
    // T6 clear with WDGA set is an immediate reset (RM0385 §28.3.3 note), and W < 0x40 means
    // the window never opens.
    if (config.prescaler_log2 > k_prescaler_log2_max || config.counter < k_counter_min ||
        config.counter > k_counter_max || config.window < k_counter_min ||
        config.window > k_counter_max)
    {
        return hal::error::k_invalid;
    }
    if (config.early_wakeup && m_on_early_wakeup == nullptr)
    {
        return hal::error::k_invalid;
    }

    if (m_ownership != nullptr && !m_owns_lease)
    {
        const std::int32_t lease_rc = m_ownership->acquire(m_lease_slot, m_owner_id, m_env->domain);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
        m_owns_lease = true;
    }
    if (!m_clock_enabled && m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(m_desc->clock_token);
        if (clk_rc != hal::error::k_ok)
        {
            const std::int32_t rel_rc = release_resources();
            return (rel_rc != hal::error::k_ok) ? rel_rc : clk_rc;
        }
    }
    m_clock_enabled = true;

    m_env->bus->clear_bus_fault();
    const std::uint32_t reload = k_cr_wdga | config.counter;
    const std::uint32_t cr = m_env->bus->read32(m_desc->base, k_wwdg_cr);
    const std::uint32_t old_cfr = m_env->bus->read32(m_desc->base, k_wwdg_cfr);
    if (m_env->bus->had_bus_fault())
    {
        const std::int32_t rel_rc = release_resources();
        return (rel_rc != hal::error::k_ok) ? rel_rc : hal::error::k_io;
    }

    const bool already_active = (cr & k_cr_wdga) != 0U;
    if (already_active)
    {
        // Hardware watchdog option (RM0385 §28.3.2): the WWDG runs from reset. Every CR write is
        // a refresh checked against the current W, so reload under the old window first, then
        // install the new CFR.
        if ((cr & k_counter_mask) > (old_cfr & k_counter_mask))
        {
            const std::int32_t rel_rc = release_resources();
            return (rel_rc != hal::error::k_ok) ? rel_rc : hal::error::k_again;
        }
        m_env->bus->write32(m_desc->base, k_wwdg_sr, 0U);
        m_env->bus->write32(m_desc->base, k_wwdg_cr, reload);
        m_env->bus->write32(m_desc->base, k_wwdg_cfr, cfr_value(config));
    }
    else
    {
        // RM0385 §28.4: clear EWIF before EWI is set. CFR goes in before WDGA so the first
        // period already uses the requested prescaler and window.
        m_env->bus->write32(m_desc->base, k_wwdg_sr, 0U);
        m_env->bus->write32(m_desc->base, k_wwdg_cfr, cfr_value(config));
        if (m_env->bus->had_bus_fault())
        {
            const std::int32_t rel_rc = release_resources();
            return (rel_rc != hal::error::k_ok) ? rel_rc : hal::error::k_io;
        }
        m_env->bus->write32(m_desc->base, k_wwdg_cr, reload);
    }

    // From here the watchdog may be running and nothing can undo it, so keep the lease, the
    // clock and the started state even if the bus reported a fault.
    m_started = true;
    m_config = config;
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    if (config.early_wakeup && m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(m_desc->early_wakeup_irq, m_desc->irq_priority);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_wwdg_driver::refresh(bool force) noexcept
{
    if (!env_ok() || !m_started)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    if (!force)
    {
        // The counter only counts down, so a value read at or below W stays legal until the
        // write lands.
        const std::uint32_t cr = m_env->bus->read32(m_desc->base, k_wwdg_cr);
        if (m_env->bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if ((cr & k_counter_mask) > m_config.window)
        {
            return hal::error::k_again;
        }
    }
    m_env->bus->write32(m_desc->base, k_wwdg_cr, k_cr_wdga | m_config.counter);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_wwdg_driver::read_counter(std::uint8_t& out_counter) noexcept
{
    out_counter = 0U;
    if (!env_ok() || !m_clock_enabled)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t cr = m_env->bus->read32(m_desc->base, k_wwdg_cr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_counter = static_cast<std::uint8_t>(cr & k_counter_mask);
    return hal::error::k_ok;
}

std::int32_t stm32_wwdg_driver::deinit() noexcept
{
    if (!env_ok())
    {
        return hal::error::k_invalid;
    }
    if (m_started)
    {
        return hal::error::k_perm;
    }
    return release_resources();
}

bool stm32_wwdg_driver::is_started() const noexcept
{
    return m_started;
}

const wwdg_config& stm32_wwdg_driver::config() const noexcept
{
    return m_config;
}

// ── Early wake-up interrupt ──────────────────────────────────

std::int32_t
stm32_wwdg_driver::set_early_wakeup_callback(wwdg_early_wakeup_callback_fn on_early_wakeup,
                                             void* arg) noexcept
{
    if (!env_ok())
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_on_early_wakeup = on_early_wakeup;
    m_early_wakeup_arg = arg;
    return hal::error::k_ok;
}

std::int32_t stm32_wwdg_driver::enable_early_wakeup() noexcept
{
    if (!env_ok() || !m_started || m_on_early_wakeup == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    // RM0385 §28.4 order: clear EWIF (rc_w0), then set EWI. EWI is set-only (RM0385 §28.5.2),
    // so this cannot be undone before the next reset.
    m_env->bus->write32(m_desc->base, k_wwdg_sr, 0U);
    wwdg_config armed = m_config;
    armed.early_wakeup = true;
    m_env->bus->write32(m_desc->base, k_wwdg_cfr, cfr_value(armed));
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    m_config.early_wakeup = true;
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(m_desc->early_wakeup_irq, m_desc->irq_priority);
    }
    return hal::error::k_ok;
}

bool stm32_wwdg_driver::handle_irq() noexcept
{
    if (!env_ok())
    {
        return false;
    }
    const std::uint32_t sr = m_env->bus->read32(m_desc->base, k_wwdg_sr);
    if ((sr & k_sr_ewif) == 0U)
    {
        return false;
    }
    // EWIF is rc_w0 and the other SR bits are reserved, so writing 0 clears exactly EWIF.
    m_env->bus->write32(m_desc->base, k_wwdg_sr, 0U);

    wwdg_early_wakeup_callback_fn cb = nullptr;
    void* arg = nullptr;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cb = m_on_early_wakeup;
        arg = m_early_wakeup_arg;
    }
    if (cb != nullptr)
    {
        cb(arg);
    }
    return true;
}

} // namespace hephaestus::drivers
