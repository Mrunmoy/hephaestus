// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/timer_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// Register offsets (RM0033 §14-16, RM0090 §18-19, RM0433 §39/42).
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_cr2 = 0x04U;
constexpr std::uint32_t k_dier = 0x0CU;
constexpr std::uint32_t k_sr = 0x10U;
constexpr std::uint32_t k_egr = 0x14U;
constexpr std::uint32_t k_ccmr1 = 0x18U;
constexpr std::uint32_t k_ccmr2 = 0x1CU;
constexpr std::uint32_t k_ccer = 0x20U;
constexpr std::uint32_t k_cnt = 0x24U;
constexpr std::uint32_t k_psc = 0x28U;
constexpr std::uint32_t k_arr = 0x2CU;
constexpr std::uint32_t k_ccr1 = 0x34U;

constexpr std::uint32_t k_cr1_cen = 1U << 0U;
constexpr std::uint32_t k_cr1_urs = 1U << 2U;
constexpr std::uint32_t k_cr1_opm = 1U << 3U;
constexpr std::uint32_t k_cr1_arpe = 1U << 7U;
constexpr std::uint32_t k_cr2_mms_mask = 0x7U << 4U;
constexpr std::uint32_t k_dier_uie = 1U << 0U;
constexpr std::uint32_t k_egr_ug = 1U << 0U;
constexpr std::uint32_t k_sr_uif = 1U << 0U;

constexpr stm32_timer_descriptor make_stm32_timer_desc() noexcept
{
    return stm32_timer_descriptor{{{
        {0x40000000U, clock_token_timer(hal::timer_id::tim2), 28U, true, true},
        {0x40000400U, clock_token_timer(hal::timer_id::tim3), 29U, false, true},
        {0x40000800U, clock_token_timer(hal::timer_id::tim4), 30U, false, true},
        {0x40000C00U, clock_token_timer(hal::timer_id::tim5), 50U, true, true},
        {0x40001000U, clock_token_timer(hal::timer_id::tim6), 54U, false, false},
        {0x40001400U, clock_token_timer(hal::timer_id::tim7), 55U, false, false},
    }}};
}

[[nodiscard]] bool is_valid_id(hal::timer_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < hal::k_timer_count;
}

[[nodiscard]] bool is_valid_channel(hal::timer_channel ch) noexcept
{
    return static_cast<std::uint8_t>(ch) <= static_cast<std::uint8_t>(hal::timer_channel::ch4);
}
} // namespace

const stm32_timer_descriptor k_stm32f207_timer_desc = make_stm32_timer_desc();
const stm32_timer_descriptor k_stm32f407_timer_desc = make_stm32_timer_desc();
// RM0385 §22/§24: TIM2..TIM7 keep the F4 bases and IRQs (TIM6_DAC 54, TIM7 55).
const stm32_timer_descriptor k_stm32f746_timer_desc = make_stm32_timer_desc();
const stm32_timer_descriptor k_stm32h743_timer_desc = make_stm32_timer_desc();

stm32_timer_driver::stm32_timer_driver(const stm32_timer_descriptor& desc, core::environment& env,
                                       core::ownership_registry* ownership,
                                       std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_timer_driver::acquire_timer(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = static_cast<std::size_t>(id);
    if (m_ownership != nullptr && !m_state[idx].owns_lease)
    {
        const std::int32_t rc = m_ownership->acquire(idx, m_owner_id, m_env->domain);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
        m_state[idx].owns_lease = true;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_timer_driver::init(const hal::timer_config& config) noexcept
{
    const std::int32_t lease = acquire_timer(config.id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::size_t idx = static_cast<std::size_t>(config.id);
    const auto& inst = m_desc->instances[idx];
    if (!inst.is_32bit && config.period > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t clk = ensure_timer_clock(idx);
    if (clk != hal::error::k_ok)
    {
        return clk;
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
    // Clear ARPE before updating PSC/ARR so shadow preload registers latch immediately (RM0090
    // §18.4.1).
    m_env->bus->write32(inst.base, k_cr1, 0U);
    m_env->bus->write32(inst.base, k_psc, config.prescaler);
    m_env->bus->write32(inst.base, k_arr, config.period);

    std::uint32_t cr1 = k_cr1_urs;
    if (config.auto_reload)
    {
        cr1 |= k_cr1_arpe;
    }
    if (config.one_pulse)
    {
        cr1 |= k_cr1_opm;
    }
    m_env->bus->write32(inst.base, k_cr1, cr1);
    m_env->bus->write32(inst.base, k_cnt, 0U);
    m_env->bus->write32(inst.base, k_egr, k_egr_ug);
    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    m_state[idx].initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_timer_driver::deinit(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    std::int32_t rc = stop(id);
    const std::size_t idx = static_cast<std::size_t>(id);
    m_state[idx].initialized = false;
    if (m_state[idx].clock_on && m_env->clocks != nullptr)
    {
        const std::int32_t dis =
            m_env->clocks->disable_peripheral(m_desc->instances[idx].clock_token);
        m_state[idx].clock_on = false;
        if (rc == hal::error::k_ok && dis != hal::error::k_ok && dis != hal::error::k_no_entry)
        {
            rc = dis;
        }
    }
    if (m_ownership != nullptr && m_state[idx].owns_lease)
    {
        const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        m_state[idx].owns_lease = false;
        if (rc == hal::error::k_ok)
        {
            rc = rel;
        }
    }
    return rc;
}

std::int32_t stm32_timer_driver::ensure_timer_clock(std::size_t idx) noexcept
{
    if (m_state[idx].clock_on || m_env == nullptr || m_env->clocks == nullptr || m_desc == nullptr)
    {
        return hal::error::k_ok;
    }
    const std::int32_t clk = m_env->clocks->enable_peripheral(m_desc->instances[idx].clock_token);
    if (clk != hal::error::k_ok && clk != hal::error::k_no_entry)
    {
        return clk;
    }
    if (clk == hal::error::k_ok)
    {
        m_state[idx].clock_on = true;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_timer_driver::start(hal::timer_id id, hal::timer_callback_fn callback,
                                       void* arg) noexcept
{
    const std::int32_t lease = acquire_timer(id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& inst = m_desc->instances[idx];
    const std::int32_t clk = ensure_timer_clock(idx);
    if (clk != hal::error::k_ok)
    {
        return clk;
    }
    m_env->bus->clear_bus_fault();

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_state[idx].callback = callback;
        m_state[idx].arg = arg;

        if (callback != nullptr)
        {
            m_env->bus->set_bits32(inst.base, k_dier, k_dier_uie);
            if (m_env->irqs != nullptr)
            {
                m_env->irqs->enable_line(inst.irq_id, 0xA0U);
            }
        }
        else
        {
            m_env->bus->clear_bits32(inst.base, k_dier, k_dier_uie);
        }
        m_env->bus->set_bits32(inst.base, k_cr1, k_cr1_cen);
    }

    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::stop(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& inst = m_desc->instances[idx];
    m_env->bus->clear_bus_fault();

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
        m_env->bus->clear_bits32(inst.base, k_dier, k_dier_uie);
        if (m_env->irqs != nullptr)
        {
            m_env->irqs->disable_line(inst.irq_id);
        }
        m_state[idx].callback = nullptr;
        m_state[idx].arg = nullptr;
    }

    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::get_count(hal::timer_id id,
                                           std::uint32_t& out_count) const noexcept
{
    out_count = 0U;
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    out_count = m_env->bus->read32(inst.base, k_cnt);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::set_count(hal::timer_id id, std::uint32_t count) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    if (!inst.is_32bit && count > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_cnt, count);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::set_period(hal::timer_id id, std::uint32_t period) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    if (!inst.is_32bit && period > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_arr, period);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::set_prescaler(hal::timer_id id, std::uint16_t prescaler) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_psc, prescaler);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::set_trgo(hal::timer_id id, hal::timer_trgo mode) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (static_cast<std::uint8_t>(mode) > static_cast<std::uint8_t>(hal::timer_trgo::update))
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->modify32(inst.base, k_cr2, k_cr2_mms_mask, static_cast<std::uint32_t>(mode) << 4U);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::pwm_init(const hal::pwm_config& config) noexcept
{
    if (!is_valid_id(config.id) || !is_valid_channel(config.channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = static_cast<std::size_t>(config.id);
    if (m_desc == nullptr || !m_desc->instances[idx].has_capture_compare)
    {
        return hal::error::k_no_sys;
    }
    const auto& inst = m_desc->instances[idx];
    if (!inst.is_32bit && (config.period > 0xFFFFU || config.duty > 0xFFFFU))
    {
        return hal::error::k_invalid;
    }

    const std::int32_t lease = acquire_timer(config.id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uint8_t ch_idx = static_cast<std::uint8_t>(config.channel);
    const std::uint32_t ccmr_off = (ch_idx < 2U) ? k_ccmr1 : k_ccmr2;
    const std::uint32_t ccmr_shift = ((ch_idx & 1U) == 0U) ? 0U : 8U;
    const std::uint32_t cc_bit = static_cast<std::uint32_t>(ch_idx) * 4U;

    m_env->bus->clear_bus_fault();
    m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
    m_env->bus->write32(inst.base, k_psc, config.prescaler);
    m_env->bus->write32(inst.base, k_arr, config.period);

    m_env->bus->modify32(inst.base, ccmr_off, 0xFFU << ccmr_shift, 0x68U << ccmr_shift);
    m_env->bus->write32(inst.base, k_ccr1 + static_cast<std::uint32_t>(ch_idx) * 4U, config.duty);

    const std::uint32_t ccer_val =
        (1U << cc_bit) | (config.active_high ? 0U : (1U << (cc_bit + 1U)));
    m_env->bus->modify32(inst.base, k_ccer, 0x3U << cc_bit, ccer_val);
    m_env->bus->set_bits32(inst.base, k_cr1, k_cr1_arpe);
    m_env->bus->write32(inst.base, k_egr, k_egr_ug);
    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);

    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::pwm_start(hal::timer_id id, hal::timer_channel channel) noexcept
{
    if (!is_valid_id(id) || !is_valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    if (!inst.has_capture_compare)
    {
        return hal::error::k_no_sys;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(inst.base, k_ccer, 1U << (static_cast<std::uint32_t>(channel) * 4U));
    m_env->bus->set_bits32(inst.base, k_cr1, k_cr1_cen);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::pwm_stop(hal::timer_id id, hal::timer_channel channel) noexcept
{
    if (!is_valid_id(id) || !is_valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    if (!inst.has_capture_compare)
    {
        return hal::error::k_no_sys;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->clear_bits32(inst.base, k_ccer, 1U << (static_cast<std::uint32_t>(channel) * 4U));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::pwm_set_duty(hal::timer_id id, hal::timer_channel channel,
                                              std::uint32_t duty) noexcept
{
    if (!is_valid_id(id) || !is_valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const auto& inst = m_desc->instances[static_cast<std::size_t>(id)];
    if (!inst.has_capture_compare)
    {
        return hal::error::k_no_sys;
    }
    if (!inst.is_32bit && duty > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_ccr1 + static_cast<std::uint32_t>(channel) * 4U, duty);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_timer_driver::delay_us(hal::timer_id delay_timer, std::uint32_t us,
                                          std::uint32_t max_stall_polls) noexcept
{
    if (us == 0U)
    {
        return hal::error::k_ok;
    }
    if (!is_valid_id(delay_timer) || m_desc == nullptr || m_env == nullptr ||
        m_env->bus == nullptr || max_stall_polls == 0U)
    {
        return hal::error::k_invalid;
    }

    const auto& inst = m_desc->instances[static_cast<std::size_t>(delay_timer)];
    constexpr std::uint32_t k_max_chunk = 65000U;
    std::uint32_t remaining = us;

    m_env->bus->clear_bus_fault();
    const std::int32_t clk_rc = ensure_timer_clock(static_cast<std::size_t>(delay_timer));
    if (clk_rc != hal::error::k_ok)
    {
        return clk_rc;
    }

    m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
    if (m_env->clocks != nullptr)
    {
        const std::uint32_t clk_hz = m_env->clocks->peripheral_clock_hz(inst.clock_token);
        if (clk_hz >= 1000000U)
        {
            const std::uint32_t psc = (clk_hz / 1000000U) - 1U;
            m_env->bus->write32(inst.base, k_psc, (psc > 0xFFFFU) ? 0xFFFFU : psc);
        }
    }
    m_env->bus->write32(inst.base, k_arr, 0xFFFFU);
    m_env->bus->write32(inst.base, k_egr, k_egr_ug);
    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);

    while (remaining > 0U)
    {
        const std::uint32_t chunk = (remaining > k_max_chunk) ? k_max_chunk : remaining;
        m_env->bus->write32(inst.base, k_cnt, 0U);
        m_env->bus->set_bits32(inst.base, k_cr1, k_cr1_cen);

        std::uint32_t prev = 0U;
        std::uint32_t stale_polls = 0U;
        while (true)
        {
            const std::uint32_t now = m_env->bus->read32(inst.base, k_cnt);
            if (m_env->bus->had_bus_fault())
            {
                m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
                return hal::error::k_io;
            }
            if (now >= chunk)
            {
                break;
            }
            if (now == prev)
            {
                ++stale_polls;
                if (stale_polls >= max_stall_polls)
                {
                    m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
                    return hal::error::k_timed_out;
                }
            }
            else
            {
                prev = now;
                stale_polls = 0U;
            }
        }
        remaining -= chunk;
    }
    m_env->bus->clear_bits32(inst.base, k_cr1, k_cr1_cen);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool stm32_timer_driver::handle_irq(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return false;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& inst = m_desc->instances[idx];
    const std::uint32_t sr = m_env->bus->read32(inst.base, k_sr);
    if ((sr & k_sr_uif) == 0U)
    {
        return false;
    }

    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);

    hal::timer_callback_fn cb = nullptr;
    void* arg = nullptr;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cb = m_state[idx].callback;
        arg = m_state[idx].arg;
    }
    if (cb != nullptr)
    {
        cb(arg);
    }
    return true;
}

} // namespace hephaestus::drivers
