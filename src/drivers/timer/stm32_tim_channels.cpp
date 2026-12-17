// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/tim_channel_driver.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace hephaestus::drivers
{
namespace
{
// Diagnostic counters saturate instead of wrapping, so a large count never reads as small.
void saturating_add(std::uint32_t& counter, std::uint32_t amount) noexcept
{
    counter = (amount > 0xFFFFFFFFU - counter) ? 0xFFFFFFFFU : counter + amount;
}

// Register offsets, RM0385 §22.4.26 (TIM1/TIM8), §23.4.24 (TIM2..TIM5), §24.4.14 (TIM9/TIM12),
// §24.5.13 (TIM10/11/13/14). Offsets are shared; registers a timer lacks are never accessed.
constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_dier = 0x0CU;
constexpr std::uint32_t k_sr = 0x10U;
constexpr std::uint32_t k_egr = 0x14U;
constexpr std::uint32_t k_ccmr1 = 0x18U;
constexpr std::uint32_t k_ccmr2 = 0x1CU;
constexpr std::uint32_t k_ccer = 0x20U;
constexpr std::uint32_t k_cnt = 0x24U;
constexpr std::uint32_t k_psc = 0x28U;
constexpr std::uint32_t k_arr = 0x2CU;
constexpr std::uint32_t k_rcr = 0x30U;
constexpr std::uint32_t k_ccr1 = 0x34U;
constexpr std::uint32_t k_bdtr = 0x44U;

constexpr std::uint32_t k_cr1_cen = 1U << 0U;
constexpr std::uint32_t k_cr1_urs = 1U << 2U;
constexpr std::uint32_t k_cr1_arpe = 1U << 7U;
constexpr std::uint32_t k_dier_uie = 1U << 0U;
constexpr std::uint32_t k_sr_uif = 1U << 0U;
constexpr std::uint32_t k_egr_ug = 1U << 0U;

// CCMRx channel field (RM0385 §22.4.7/§22.4.8): CCxS[1:0], OCxFE/ICxPSC, OCxPE, OCxM[2:0] /
// ICxF[3:0] in one byte, plus the non-contiguous OCxM[3] at bit 16 (CH1/CH3) or 24 (CH2/CH4).
constexpr std::uint32_t k_ccmr_field_mask = 0xFFU;
constexpr std::uint32_t k_ccmr_ocpe = 1U << 3U;
constexpr std::uint32_t k_ccmr_ocm_shift = 4U;
constexpr std::uint32_t k_ccmr_icpsc_shift = 2U;
constexpr std::uint32_t k_ccmr_icf_shift = 4U;
constexpr std::uint32_t k_ccmr_ocm3 = 1U << 16U;

// CCER per-channel nibble (RM0385 §22.4.11): CCxE, CCxP, CCxNE, CCxNP.
constexpr std::uint32_t k_ccer_e = 1U << 0U;
constexpr std::uint32_t k_ccer_p = 1U << 1U;
constexpr std::uint32_t k_ccer_ne = 1U << 2U;
constexpr std::uint32_t k_ccer_np = 1U << 3U;
constexpr std::uint32_t k_ccer_nibble = 0xFU;

// BDTR (RM0385 §22.4.20).
constexpr std::uint32_t k_bdtr_bke = 1U << 12U;
constexpr std::uint32_t k_bdtr_bkp = 1U << 13U;
constexpr std::uint32_t k_bdtr_aoe = 1U << 14U;
constexpr std::uint32_t k_bdtr_moe = 1U << 15U;

constexpr std::uint8_t k_option_offset = 0x50U;

[[nodiscard]] constexpr std::uint32_t ccmr_offset(std::uint8_t channel) noexcept
{
    return (channel <= 2U) ? k_ccmr1 : k_ccmr2;
}

[[nodiscard]] constexpr std::uint32_t ccmr_shift(std::uint8_t channel) noexcept
{
    return ((static_cast<std::uint32_t>(channel) - 1U) & 1U) * 8U;
}

[[nodiscard]] constexpr std::uint32_t ccmr_channel_mask(std::uint8_t channel) noexcept
{
    return (k_ccmr_field_mask << ccmr_shift(channel)) | (k_ccmr_ocm3 << ccmr_shift(channel));
}

[[nodiscard]] constexpr std::uint32_t ccer_shift(std::uint8_t channel) noexcept
{
    return (static_cast<std::uint32_t>(channel) - 1U) * 4U;
}

[[nodiscard]] constexpr std::uint32_t ccr_offset(std::uint8_t channel) noexcept
{
    return k_ccr1 + (static_cast<std::uint32_t>(channel) - 1U) * 4U;
}

[[nodiscard]] constexpr std::uint32_t ccif_bit(std::uint8_t channel) noexcept
{
    return 1U << channel;
}

[[nodiscard]] constexpr std::uint32_t ccof_bit(std::uint8_t channel) noexcept
{
    return 1U << (8U + channel);
}

[[nodiscard]] constexpr std::uint32_t ccie_bit(std::uint8_t channel) noexcept
{
    return 1U << channel;
}

static_assert(ccmr_channel_mask(1U) == 0x000100FFU);
static_assert(ccmr_channel_mask(2U) == 0x0100FF00U);
static_assert(ccmr_channel_mask(4U) == 0x0100FF00U && ccmr_offset(4U) == k_ccmr2);
static_assert(ccof_bit(4U) == (1U << 12U) && ccif_bit(4U) == (1U << 4U));
static_assert(ccr_offset(4U) == 0x40U);

[[nodiscard]] constexpr stm32_tim_instance_desc
make_tim(std::uintptr_t base, std::uint8_t number, std::uint16_t update_irq, std::uint16_t cc_irq,
         std::uint8_t counter_bits, std::uint8_t channels, bool advanced, bool slave, bool on_apb2,
         std::uint8_t option_offset = 0U, std::uint32_t option_mask = 0U) noexcept
{
    stm32_tim_instance_desc d{};
    d.base = base;
    d.clock_token = clock_token_stm32_tim(number);
    d.update_irq = update_irq;
    d.cc_irq = cc_irq;
    d.counter_bits = counter_bits;
    d.channel_count = channels;
    d.advanced = advanced;
    d.has_slave_controller = slave;
    d.on_apb2 = on_apb2;
    d.option_offset = option_offset;
    d.option_mask = option_mask;
    return d;
}

// RM0385 Rev 9 Table 1 (addresses, buses), Table 46 (NVIC positions). TIM9..TIM14 share vectors
// with TIM1/TIM8 break, update and trigger/commutation lines.
constexpr stm32_tim_channels_descriptor make_f746_desc() noexcept
{
    stm32_tim_channels_descriptor d{};
    d.timers[1] = make_tim(0x40010000U, 1U, 25U, 27U, 16U, 4U, true, true, true);
    d.timers[2] = make_tim(0x40000000U, 2U, 28U, 28U, 32U, 4U, false, true, false, k_option_offset,
                           3U << 10U);
    d.timers[3] = make_tim(0x40000400U, 3U, 29U, 29U, 16U, 4U, false, true, false);
    d.timers[4] = make_tim(0x40000800U, 4U, 30U, 30U, 16U, 4U, false, true, false);
    d.timers[5] =
        make_tim(0x40000C00U, 5U, 50U, 50U, 32U, 4U, false, true, false, k_option_offset, 3U << 6U);
    // Basic timers: no channels, rejected with k_no_sys.
    d.timers[6] = make_tim(0x40001000U, 6U, 54U, 54U, 16U, 0U, false, false, false);
    d.timers[7] = make_tim(0x40001400U, 7U, 55U, 55U, 16U, 0U, false, false, false);
    d.timers[8] = make_tim(0x40010400U, 8U, 44U, 46U, 16U, 4U, true, true, true);
    d.timers[9] = make_tim(0x40014000U, 9U, 24U, 24U, 16U, 2U, false, true, true);
    d.timers[10] = make_tim(0x40014400U, 10U, 25U, 25U, 16U, 1U, false, false, true);
    d.timers[11] =
        make_tim(0x40014800U, 11U, 26U, 26U, 16U, 1U, false, false, true, k_option_offset, 3U);
    d.timers[12] = make_tim(0x40001800U, 12U, 43U, 43U, 16U, 2U, false, true, false);
    d.timers[13] = make_tim(0x40001C00U, 13U, 44U, 44U, 16U, 1U, false, false, false);
    d.timers[14] = make_tim(0x40002000U, 14U, 45U, 45U, 16U, 1U, false, false, false);
    return d;
}

} // namespace

constinit const stm32_tim_channels_descriptor k_stm32f746_tim_channels_desc = make_f746_desc();

static_assert(std::is_trivially_destructible_v<stm32_tim_channel_driver>);

stm32_tim_channel_driver::stm32_tim_channel_driver(const stm32_tim_channels_descriptor& desc,
                                                   core::environment& env,
                                                   core::ownership_registry* ownership,
                                                   std::size_t lease_base,
                                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_base(lease_base)
    , m_owner_id(owner_id)
{
}

// ── Validation helpers ──────────────────────────────────────
std::int32_t stm32_tim_channel_driver::check_timer(std::uint8_t tim) const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (tim == 0U || tim > k_stm32_tim_max_number)
    {
        return hal::error::k_invalid;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    if (inst.base == 0U)
    {
        return hal::error::k_invalid;
    }
    if (inst.channel_count == 0U)
    {
        return hal::error::k_no_sys;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::check_ready(std::uint8_t tim) const noexcept
{
    const std::int32_t rc = check_timer(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    return m_state[tim].initialized ? hal::error::k_ok : hal::error::k_invalid;
}

std::int32_t stm32_tim_channel_driver::check_channel(std::uint8_t tim,
                                                     std::uint8_t channel) const noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (channel == 0U || channel > m_desc->timers[tim].channel_count ||
        channel > k_stm32_tim_max_channels)
    {
        return hal::error::k_invalid;
    }
    return hal::error::k_ok;
}

std::uint32_t stm32_tim_channel_driver::max_count(std::uint8_t tim) const noexcept
{
    return (m_desc->timers[tim].counter_bits == 32U) ? 0xFFFFFFFFU : 0xFFFFU;
}

// ── Ownership and unwinding ─────────────────────────────────
std::int32_t stm32_tim_channel_driver::acquire_channel(std::uint8_t tim,
                                                       std::uint8_t channel) noexcept
{
    channel_state& ch = m_state[tim].channels[channel - 1U];
    if (m_ownership == nullptr || ch.owns_lease)
    {
        return hal::error::k_ok;
    }
    const std::size_t slot = stm32_tim_channel_lease_slot(tim, channel);
    if (m_lease_base > std::numeric_limits<std::size_t>::max() - slot)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t rc = m_ownership->acquire(m_lease_base + slot, m_owner_id, m_env->domain);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    ch.owns_lease = true;
    return hal::error::k_ok;
}

void stm32_tim_channel_driver::unwind_channel_lease(std::uint8_t tim, std::uint8_t channel) noexcept
{
    channel_state& ch = m_state[tim].channels[channel - 1U];
    if (m_ownership != nullptr && ch.owns_lease)
    {
        const std::int32_t rc = m_ownership->release(
            m_lease_base + stm32_tim_channel_lease_slot(tim, channel), m_owner_id);
        if (rc != hal::error::k_ok)
        {
            saturating_add(m_stats.rollback_failures, 1U);
        }
    }
    ch.owns_lease = false;
}

void stm32_tim_channel_driver::unwind_timebase(std::uint8_t tim) noexcept
{
    timer_state& st = m_state[tim];
    if (st.clock_on && m_env->clocks != nullptr)
    {
        const std::int32_t rc = m_env->clocks->disable_peripheral(m_desc->timers[tim].clock_token);
        if (rc != hal::error::k_ok)
        {
            saturating_add(m_stats.rollback_failures, 1U);
        }
    }
    st.clock_on = false;
    if (m_ownership != nullptr && st.owns_lease)
    {
        const std::int32_t rc =
            m_ownership->release(m_lease_base + stm32_tim_timebase_lease_slot(tim), m_owner_id);
        if (rc != hal::error::k_ok)
        {
            saturating_add(m_stats.rollback_failures, 1U);
        }
    }
    st.owns_lease = false;
}

// ── IRQ line bookkeeping ────────────────────────────────────
bool stm32_tim_channel_driver::cc_irq_needed(const timer_state& state) const noexcept
{
    for (const channel_state& ch : state.channels)
    {
        if (ch.irq_enabled)
        {
            return true;
        }
    }
    return false;
}

bool stm32_tim_channel_driver::line_in_use(std::uint16_t irq) const noexcept
{
    for (std::uint8_t t = 1U; t <= k_stm32_tim_max_number; ++t)
    {
        const stm32_tim_instance_desc& inst = m_desc->timers[t];
        const timer_state& st = m_state[t];
        if (st.update_irq_armed && inst.update_irq == irq)
        {
            return true;
        }
        if (inst.cc_irq == irq && cc_irq_needed(st))
        {
            return true;
        }
    }
    return false;
}

void stm32_tim_channel_driver::disarm_line(std::uint16_t irq) noexcept
{
    // TIM1/TIM8 update and trigger vectors are shared with TIM9..TIM14 (RM0385 Table 46): a
    // line stays enabled while any timer of this driver still needs it.
    if (m_env->irqs != nullptr && !line_in_use(irq))
    {
        m_env->irqs->disable_line(irq);
    }
}

// ── Time base ───────────────────────────────────────────────
std::int32_t stm32_tim_channel_driver::init_timebase(std::uint8_t tim, std::uint16_t prescaler,
                                                     std::uint32_t auto_reload,
                                                     std::uint32_t timer_clock_hz) noexcept
{
    const std::int32_t rc = check_timer(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (auto_reload == 0U || auto_reload > max_count(tim))
    {
        return hal::error::k_invalid;
    }

    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    timer_state& st = m_state[tim];
    const bool fresh = !st.initialized;
    if (fresh)
    {
        if (m_ownership != nullptr && !st.owns_lease)
        {
            const std::size_t slot = stm32_tim_timebase_lease_slot(tim);
            if (m_lease_base > std::numeric_limits<std::size_t>::max() - slot)
            {
                return hal::error::k_invalid;
            }
            const std::int32_t lease =
                m_ownership->acquire(m_lease_base + slot, m_owner_id, m_env->domain);
            if (lease != hal::error::k_ok)
            {
                return lease;
            }
            st.owns_lease = true;
        }
        if (m_env->clocks != nullptr && !st.clock_on)
        {
            const std::int32_t clk = m_env->clocks->enable_peripheral(inst.clock_token);
            if (clk != hal::error::k_ok)
            {
                unwind_timebase(tim);
                return clk;
            }
            st.clock_on = true;
        }
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_cr1, 0U);
    m_env->bus->write32(inst.base, k_psc, prescaler);
    m_env->bus->write32(inst.base, k_arr, auto_reload);
    if (inst.advanced)
    {
        m_env->bus->write32(inst.base, k_rcr, 0U);
    }
    // URS = 1 before UG so the forced update reloads PSC/ARR shadows without raising an update
    // interrupt (RM0385 §22.4.1 URS, §22.4.6 UG). UIF is cleared anyway for a stale flag;
    // writing ~UIF leaves every other rc_w0 flag untouched.
    m_env->bus->write32(inst.base, k_cr1, k_cr1_urs | k_cr1_arpe);
    m_env->bus->write32(inst.base, k_egr, k_egr_ug);
    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);
    if (m_env->bus->had_bus_fault())
    {
        if (fresh)
        {
            unwind_timebase(tim);
        }
        return hal::error::k_io;
    }

    std::uint32_t clock_hz = timer_clock_hz;
    if (clock_hz == 0U && m_env->clocks != nullptr)
    {
        clock_hz = m_env->clocks->peripheral_clock_hz(inst.clock_token);
    }
    st.timer_clock_hz = clock_hz;
    st.prescaler = prescaler;
    st.initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::deinit(std::uint8_t tim) noexcept
{
    const std::int32_t rc = check_timer(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    timer_state& st = m_state[tim];
    if (!st.initialized)
    {
        return hal::error::k_ok;
    }

    for (std::uint8_t ch = 1U; ch <= m_desc->timers[tim].channel_count; ++ch)
    {
        const std::int32_t rel = release_channel(tim, ch);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }

    // No channel remains: stop the counter and return the timer to reset state.
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->write32(inst.base, k_cr1, 0U);
        m_env->bus->write32(inst.base, k_dier, 0U);
        if (inst.advanced)
        {
            m_env->bus->write32(inst.base, k_bdtr, 0U);
        }
        if (inst.option_offset != 0U)
        {
            m_env->bus->write32(inst.base, inst.option_offset, 0U);
        }
        m_env->bus->write32(inst.base, k_sr, 0U);
        st.on_update = nullptr;
        st.update_arg = nullptr;
        st.update_irq_armed = false;
    }
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    disarm_line(inst.update_irq);
    disarm_line(inst.cc_irq);

    std::int32_t out = hal::error::k_ok;
    if (st.clock_on && m_env->clocks != nullptr)
    {
        out = m_env->clocks->disable_peripheral(inst.clock_token);
    }
    st.clock_on = false;
    if (m_ownership != nullptr && st.owns_lease)
    {
        const std::int32_t rel =
            m_ownership->release(m_lease_base + stm32_tim_timebase_lease_slot(tim), m_owner_id);
        if (out == hal::error::k_ok)
        {
            out = rel;
        }
    }
    st.owns_lease = false;
    st.initialized = false;
    st.timer_clock_hz = 0U;
    st.prescaler = 0U;
    return out;
}

bool stm32_tim_channel_driver::is_initialized(std::uint8_t tim) const noexcept
{
    return check_ready(tim) == hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::start(std::uint8_t tim) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->set_bits32(m_desc->timers[tim].base, k_cr1, k_cr1_cen);
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::stop(std::uint8_t tim) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(m_desc->timers[tim].base, k_cr1, k_cr1_cen);
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::counter(std::uint8_t tim, std::uint32_t& out_count) noexcept
{
    out_count = 0U;
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t cnt = m_env->bus->read32(m_desc->timers[tim].base, k_cnt);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_count = cnt & max_count(tim);
    return hal::error::k_ok;
}

std::uint32_t stm32_tim_channel_driver::timer_clock_hz(std::uint8_t tim) const noexcept
{
    return (check_ready(tim) == hal::error::k_ok) ? m_state[tim].timer_clock_hz : 0U;
}

std::uint32_t stm32_tim_channel_driver::counter_clock_hz(std::uint8_t tim) const noexcept
{
    const std::uint32_t clk = timer_clock_hz(tim);
    if (clk == 0U)
    {
        return 0U;
    }
    return clk / (static_cast<std::uint32_t>(m_state[tim].prescaler) + 1U);
}

// ── Output compare / PWM ────────────────────────────────────
std::int32_t
stm32_tim_channel_driver::configure_output_compare(std::uint8_t tim, std::uint8_t channel,
                                                   const tim_output_config& config) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint32_t mode = static_cast<std::uint32_t>(config.mode);
    const std::uint32_t pol = static_cast<std::uint32_t>(config.polarity);
    const std::uint32_t npol = static_cast<std::uint32_t>(config.complementary_polarity);
    if (mode > 7U || pol > 1U || npol > 1U || config.compare > max_count(tim))
    {
        return hal::error::k_invalid;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    // Complementary outputs exist on TIM1/TIM8 CH1..CH3 only (RM0385 §22.4.11, CC4NE reserved).
    if (config.complementary_enable && (!inst.advanced || channel > 3U))
    {
        return hal::error::k_no_sys;
    }

    channel_state& ch = m_state[tim].channels[channel - 1U];
    const bool fresh = !ch.owns_lease;
    const std::int32_t lease = acquire_channel(tim, channel);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uint32_t shift = ccmr_shift(channel);
    const std::uint32_t field = ((mode << k_ccmr_ocm_shift) | (config.preload ? k_ccmr_ocpe : 0U))
                                << shift;
    std::uint32_t ccer = k_ccer_e | (pol != 0U ? k_ccer_p : 0U);
    if (config.complementary_enable)
    {
        ccer |= k_ccer_ne | (npol != 0U ? k_ccer_np : 0U);
    }
    const std::uint32_t ccer_shift_bits = ccer_shift(channel);
    const bool had_irq = ch.irq_enabled;

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        // CCxS is writable only while CCxE = 0 (RM0385 §22.4.7 note), so disable first.
        m_env->bus->clear_bits32(inst.base, k_ccer, k_ccer_nibble << ccer_shift_bits);
        m_env->bus->clear_bits32(inst.base, k_dier, ccie_bit(channel));
        // OCxM[3] is left 0: only the classic 3-bit modes are offered.
        m_env->bus->modify32(inst.base, ccmr_offset(channel), ccmr_channel_mask(channel), field);
        m_env->bus->write32(inst.base, ccr_offset(channel), config.compare);
        m_env->bus->set_bits32(inst.base, k_ccer, ccer << ccer_shift_bits);
        ch.irq_enabled = false;
        ch.on_capture = nullptr;
        ch.arg = nullptr;
    }
    if (had_irq)
    {
        disarm_line(inst.cc_irq);
    }
    if (m_env->bus->had_bus_fault())
    {
        if (fresh)
        {
            unwind_channel_lease(tim, channel);
            ch.role = tim_channel_role::unused;
        }
        return hal::error::k_io;
    }
    ch.role = tim_channel_role::output;
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::configure_pwm(std::uint8_t tim, std::uint8_t channel,
                                                     const tim_pwm_config& config) noexcept
{
    tim_output_config out{};
    if (config.mode == tim_pwm_mode::mode1)
    {
        out.mode = tim_oc_mode::pwm_mode1;
    }
    else if (config.mode == tim_pwm_mode::mode2)
    {
        out.mode = tim_oc_mode::pwm_mode2;
    }
    else
    {
        return hal::error::k_invalid;
    }
    out.polarity = config.polarity;
    out.compare = config.compare;
    out.preload = config.preload;
    out.complementary_enable = config.complementary_enable;
    out.complementary_polarity = config.complementary_polarity;
    return configure_output_compare(tim, channel, out);
}

std::int32_t stm32_tim_channel_driver::set_compare(std::uint8_t tim, std::uint8_t channel,
                                                   std::uint32_t value) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (m_state[tim].channels[channel - 1U].role != tim_channel_role::output ||
        value > max_count(tim))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->timers[tim].base, ccr_offset(channel), value);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::configure_break_dead_time(
    std::uint8_t tim, const tim_break_dead_time_config& config) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (!m_desc->timers[tim].advanced)
    {
        return hal::error::k_no_sys;
    }
    if (static_cast<std::uint32_t>(config.break_polarity) > 1U)
    {
        return hal::error::k_invalid;
    }
    std::uint8_t dtg = 0U;
    const std::int32_t enc = tim_encode_dead_time(config.dead_time_ticks, dtg);
    if (enc != hal::error::k_ok)
    {
        return enc;
    }
    std::uint32_t bdtr = dtg;
    bdtr |= config.break_enable ? k_bdtr_bke : 0U;
    bdtr |= (config.break_polarity == tim_break_polarity::active_high) ? k_bdtr_bkp : 0U;
    bdtr |= config.automatic_output ? k_bdtr_aoe : 0U;
    bdtr |= config.main_output_enable ? k_bdtr_moe : 0U;

    // RM0385 §22.4.20 note: LOCK-protected fields must be set in the first BDTR write, so the
    // whole register goes in one access with LOCK = 00.
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->timers[tim].base, k_bdtr, bdtr);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::set_main_output(std::uint8_t tim, bool enable) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (!m_desc->timers[tim].advanced)
    {
        return hal::error::k_no_sys;
    }
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        if (enable)
        {
            m_env->bus->set_bits32(m_desc->timers[tim].base, k_bdtr, k_bdtr_moe);
        }
        else
        {
            m_env->bus->clear_bits32(m_desc->timers[tim].base, k_bdtr, k_bdtr_moe);
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

// ── Input capture ───────────────────────────────────────────
std::int32_t stm32_tim_channel_driver::configure_capture(std::uint8_t tim, std::uint8_t channel,
                                                         const tim_capture_config& config) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint32_t edge = static_cast<std::uint32_t>(config.edge);
    const std::uint32_t input = static_cast<std::uint32_t>(config.input);
    const std::uint32_t psc = static_cast<std::uint32_t>(config.prescaler);
    if (edge > 2U || input < 1U || input > 3U || psc > 3U || config.filter > 15U)
    {
        return hal::error::k_invalid;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    // TIM10/11/13/14 define only CC1S = 01 (RM0385 §24.5.5); TRC needs a slave mode controller.
    if ((config.input == tim_capture_input::indirect && inst.channel_count < 2U) ||
        (config.input == tim_capture_input::trc && !inst.has_slave_controller))
    {
        return hal::error::k_no_sys;
    }

    channel_state& ch = m_state[tim].channels[channel - 1U];
    const bool fresh = !ch.owns_lease;
    const std::int32_t lease = acquire_channel(tim, channel);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::uint32_t field = (input | (psc << k_ccmr_icpsc_shift) |
                                 (static_cast<std::uint32_t>(config.filter) << k_ccmr_icf_shift))
                                << ccmr_shift(channel);
    // CCxNP:CCxP = 00 rising, 01 falling, 11 both (RM0385 §22.4.11).
    std::uint32_t ccer = k_ccer_e;
    if (config.edge == tim_capture_edge::falling)
    {
        ccer |= k_ccer_p;
    }
    else if (config.edge == tim_capture_edge::both)
    {
        ccer |= k_ccer_p | k_ccer_np;
    }
    const std::uint32_t ccer_shift_bits = ccer_shift(channel);
    const bool had_irq = ch.irq_enabled;

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(inst.base, k_ccer, k_ccer_nibble << ccer_shift_bits);
        m_env->bus->clear_bits32(inst.base, k_dier, ccie_bit(channel));
        m_env->bus->modify32(inst.base, ccmr_offset(channel), ccmr_channel_mask(channel), field);
        // Drop a stale capture of the previous configuration; other flags are kept.
        m_env->bus->write32(inst.base, k_sr, ~(ccif_bit(channel) | ccof_bit(channel)));
        m_env->bus->set_bits32(inst.base, k_ccer, ccer << ccer_shift_bits);
        ch.irq_enabled = false;
        ch.on_capture = nullptr;
        ch.arg = nullptr;
        ch.overcaptures = 0U;
    }
    if (had_irq)
    {
        disarm_line(inst.cc_irq);
    }
    if (m_env->bus->had_bus_fault())
    {
        if (fresh)
        {
            unwind_channel_lease(tim, channel);
            ch.role = tim_channel_role::unused;
        }
        return hal::error::k_io;
    }
    ch.role = tim_channel_role::capture;
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::read_capture(std::uint8_t tim, std::uint8_t channel,
                                                    std::uint32_t& out_value) noexcept
{
    out_value = 0U;
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    channel_state& ch = m_state[tim].channels[channel - 1U];
    if (ch.role != tim_channel_role::capture)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->timers[tim].base;
    m_env->bus->clear_bus_fault();
    const std::uint32_t sr = m_env->bus->read32(base, k_sr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    const bool overcapture = (sr & ccof_bit(channel)) != 0U;
    if ((sr & ccif_bit(channel)) == 0U && !overcapture)
    {
        return hal::error::k_no_data;
    }
    // Reading CCRx clears CCxIF in capture mode (RM0385 §22.4.5). CCxIF is never written: a
    // capture landing between the CCR read and an SR write would otherwise be dropped.
    const std::uint32_t value = m_env->bus->read32(base, ccr_offset(channel)) & max_count(tim);
    if (overcapture)
    {
        m_env->bus->write32(base, k_sr, ~ccof_bit(channel));
    }
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_value = value;
    if (overcapture)
    {
        saturating_add(ch.overcaptures, 1U);
        return hal::error::k_io;
    }
    saturating_add(m_stats.captures, 1U);
    return hal::error::k_ok;
}

std::uint32_t stm32_tim_channel_driver::overcapture_count(std::uint8_t tim,
                                                          std::uint8_t channel) const noexcept
{
    if (check_timer(tim) != hal::error::k_ok || channel == 0U ||
        channel > m_desc->timers[tim].channel_count)
    {
        return 0U;
    }
    return m_state[tim].channels[channel - 1U].overcaptures;
}

std::int32_t stm32_tim_channel_driver::enable_capture_interrupt(std::uint8_t tim,
                                                                std::uint8_t channel,
                                                                tim_capture_callback on_capture,
                                                                void* arg,
                                                                std::uint8_t priority) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    channel_state& ch = m_state[tim].channels[channel - 1U];
    if (ch.role != tim_channel_role::capture || on_capture == nullptr)
    {
        return hal::error::k_invalid;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        ch.on_capture = on_capture;
        ch.arg = arg;
        ch.irq_enabled = true;
        m_env->bus->set_bits32(inst.base, k_dier, ccie_bit(channel));
    }
    if (m_env->bus->had_bus_fault())
    {
        {
            const core::irq_lock_guard lock(*m_env->irq_guard);
            ch.on_capture = nullptr;
            ch.arg = nullptr;
            ch.irq_enabled = false;
        }
        disarm_line(inst.cc_irq);
        return hal::error::k_io;
    }
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(inst.cc_irq, priority);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::disable_capture_interrupt(std::uint8_t tim,
                                                                 std::uint8_t channel) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    channel_state& ch = m_state[tim].channels[channel - 1U];
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(inst.base, k_dier, ccie_bit(channel));
        ch.on_capture = nullptr;
        ch.arg = nullptr;
        ch.irq_enabled = false;
    }
    disarm_line(inst.cc_irq);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::enable_update_interrupt(std::uint8_t tim,
                                                               tim_update_callback on_update,
                                                               void* arg,
                                                               std::uint8_t priority) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    if (on_update == nullptr)
    {
        return hal::error::k_invalid;
    }
    timer_state& st = m_state[tim];
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        st.on_update = on_update;
        st.update_arg = arg;
        st.update_irq_armed = true;
        m_env->bus->set_bits32(inst.base, k_dier, k_dier_uie);
    }
    if (m_env->bus->had_bus_fault())
    {
        {
            const core::irq_lock_guard lock(*m_env->irq_guard);
            st.on_update = nullptr;
            st.update_arg = nullptr;
            st.update_irq_armed = false;
        }
        disarm_line(inst.update_irq);
        return hal::error::k_io;
    }
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(inst.update_irq, priority);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::disable_update_interrupt(std::uint8_t tim) noexcept
{
    const std::int32_t rc = check_ready(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    timer_state& st = m_state[tim];
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(inst.base, k_dier, k_dier_uie);
        st.on_update = nullptr;
        st.update_arg = nullptr;
        st.update_irq_armed = false;
    }
    disarm_line(inst.update_irq);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_tim_channel_driver::release_channel(std::uint8_t tim,
                                                       std::uint8_t channel) noexcept
{
    const std::int32_t rc = check_channel(tim, channel);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    channel_state& ch = m_state[tim].channels[channel - 1U];
    if (ch.role == tim_channel_role::unused && !ch.owns_lease)
    {
        return hal::error::k_ok;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->clear_bits32(inst.base, k_ccer, k_ccer_nibble << ccer_shift(channel));
        m_env->bus->clear_bits32(inst.base, k_dier, ccie_bit(channel));
        m_env->bus->clear_bits32(inst.base, ccmr_offset(channel), ccmr_channel_mask(channel));
        m_env->bus->write32(inst.base, k_sr, ~(ccif_bit(channel) | ccof_bit(channel)));
    }
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        ch.on_capture = nullptr;
        ch.arg = nullptr;
        ch.irq_enabled = false;
        ch.role = tim_channel_role::unused;
        ch.overcaptures = 0U;
    }
    disarm_line(inst.cc_irq);

    std::int32_t out = hal::error::k_ok;
    if (m_ownership != nullptr && ch.owns_lease)
    {
        out = m_ownership->release(m_lease_base + stm32_tim_channel_lease_slot(tim, channel),
                                   m_owner_id);
    }
    ch.owns_lease = false;
    return out;
}

tim_channel_role stm32_tim_channel_driver::channel_role(std::uint8_t tim,
                                                        std::uint8_t channel) const noexcept
{
    if (check_timer(tim) != hal::error::k_ok || channel == 0U ||
        channel > m_desc->timers[tim].channel_count)
    {
        return tim_channel_role::unused;
    }
    return m_state[tim].channels[channel - 1U].role;
}

// ── Input remap ─────────────────────────────────────────────
std::int32_t stm32_tim_channel_driver::set_input_remap(std::uint8_t tim,
                                                       std::uint32_t value) noexcept
{
    const std::int32_t rc = check_timer(tim);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    if (inst.option_offset == 0U)
    {
        return hal::error::k_no_sys;
    }
    if (!m_state[tim].initialized || (value & ~inst.option_mask) != 0U)
    {
        return hal::error::k_invalid;
    }
    // Every other TIMx_OR bit is reserved with reset value 0 (RM0385 §23.4.22, §23.4.23,
    // §24.5.12), so a full write is the documented value.
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, inst.option_offset, value);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

// ── IRQ dispatch ────────────────────────────────────────────
bool stm32_tim_channel_driver::handle_cc_irq(std::uint8_t tim) noexcept
{
    if (check_ready(tim) != hal::error::k_ok)
    {
        return false;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    timer_state& st = m_state[tim];

    m_env->bus->clear_bus_fault();
    const std::uint32_t sr = m_env->bus->read32(inst.base, k_sr);
    if (m_env->bus->had_bus_fault())
    {
        saturating_add(m_stats.irq_bus_faults, 1U);
        return false;
    }

    std::array<std::uint32_t, k_stm32_tim_max_channels> values{};
    std::array<tim_capture_callback, k_stm32_tim_max_channels> callbacks{};
    std::array<void*, k_stm32_tim_max_channels> args{};
    std::uint32_t overcapture_mask = 0U;
    bool serviced = false;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        for (std::uint8_t c = 1U; c <= inst.channel_count; ++c)
        {
            channel_state& ch = st.channels[c - 1U];
            if (ch.role != tim_channel_role::capture || !ch.irq_enabled || (sr & ccif_bit(c)) == 0U)
            {
                continue;
            }
            // The CCR read clears CCxIF (RM0385 §22.4.5); CCxIF is deliberately not written.
            values[c - 1U] = m_env->bus->read32(inst.base, ccr_offset(c)) & max_count(tim);
            if ((sr & ccof_bit(c)) != 0U)
            {
                overcapture_mask |= ccof_bit(c);
                saturating_add(ch.overcaptures, 1U);
            }
            callbacks[c - 1U] = ch.on_capture;
            args[c - 1U] = ch.arg;
            serviced = true;
        }
        if (overcapture_mask != 0U)
        {
            // rc_w0: writing the complement clears only the observed CCxOF bits.
            m_env->bus->write32(inst.base, k_sr, ~overcapture_mask);
        }
    }
    if (m_env->bus->had_bus_fault())
    {
        saturating_add(m_stats.irq_bus_faults, 1U);
        return false;
    }

    for (std::uint8_t c = 1U; c <= inst.channel_count; ++c)
    {
        if (callbacks[c - 1U] != nullptr)
        {
            saturating_add(m_stats.captures, 1U);
            callbacks[c - 1U](tim, c, values[c - 1U], args[c - 1U]);
        }
    }
    return serviced;
}

bool stm32_tim_channel_driver::handle_update_irq(std::uint8_t tim) noexcept
{
    if (check_ready(tim) != hal::error::k_ok)
    {
        return false;
    }
    const stm32_tim_instance_desc& inst = m_desc->timers[tim];
    timer_state& st = m_state[tim];

    m_env->bus->clear_bus_fault();
    const std::uint32_t sr = m_env->bus->read32(inst.base, k_sr);
    if (m_env->bus->had_bus_fault())
    {
        saturating_add(m_stats.irq_bus_faults, 1U);
        return false;
    }
    tim_update_callback cb = nullptr;
    void* arg = nullptr;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        if (!st.update_irq_armed || (sr & k_sr_uif) == 0U)
        {
            return false;
        }
        cb = st.on_update;
        arg = st.update_arg;
    }
    m_env->bus->write32(inst.base, k_sr, ~k_sr_uif);
    if (m_env->bus->had_bus_fault())
    {
        saturating_add(m_stats.irq_bus_faults, 1U);
        return false;
    }
    saturating_add(m_stats.updates, 1U);
    if (cb != nullptr)
    {
        cb(tim, arg);
    }
    return true;
}

bool stm32_tim_channel_driver::handle_irq(std::uint8_t tim) noexcept
{
    const bool update = handle_update_irq(tim);
    const bool capture = handle_cc_irq(tim);
    return update || capture;
}

const tim_channel_diagnostics& stm32_tim_channel_driver::diagnostics() const noexcept
{
    return m_stats;
}

} // namespace hephaestus::drivers
