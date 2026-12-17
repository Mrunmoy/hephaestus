// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dac_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0385 §16.5.15 register map.
constexpr std::uint32_t k_dac_cr = 0x00U;
constexpr std::uint32_t k_dac_swtrigr = 0x04U;
constexpr std::uint32_t k_dac_dhr12r1 = 0x08U;
constexpr std::uint32_t k_dac_dhr12l1 = 0x0CU;
constexpr std::uint32_t k_dac_dhr8r1 = 0x10U;
constexpr std::uint32_t k_dac_dhr12r2 = 0x14U;
constexpr std::uint32_t k_dac_dhr12l2 = 0x18U;
constexpr std::uint32_t k_dac_dhr8r2 = 0x1CU;
constexpr std::uint32_t k_dac_dhr12rd = 0x20U;
constexpr std::uint32_t k_dac_dhr12ld = 0x24U;
constexpr std::uint32_t k_dac_dhr8rd = 0x28U;
constexpr std::uint32_t k_dac_dor1 = 0x2CU;
constexpr std::uint32_t k_dac_dor2 = 0x30U;
constexpr std::uint32_t k_dac_sr = 0x34U;

// RM0385 §16.5.1 DAC_CR, channel1 field positions; channel2 is the same layout shifted by 16.
constexpr std::uint32_t k_cr_en = 1U << 0U;
constexpr std::uint32_t k_cr_boff = 1U << 1U;
constexpr std::uint32_t k_cr_ten = 1U << 2U;
constexpr std::uint32_t k_cr_tsel_shift = 3U;
constexpr std::uint32_t k_cr_wave_shift = 6U;
constexpr std::uint32_t k_cr_mamp_shift = 8U;
constexpr std::uint32_t k_cr_dmaen = 1U << 12U;
constexpr std::uint32_t k_cr_dmaudrie = 1U << 13U;
constexpr std::uint32_t k_cr_channel_mask = 0x3FFFU;
constexpr std::uint32_t k_channel2_shift = 16U;

// RM0385 §16.5.14 DAC_SR.
constexpr std::uint32_t k_sr_dmaudr1 = 1U << 13U;
constexpr std::uint32_t k_sr_dmaudr2 = 1U << 29U;

constexpr std::uint32_t k_wave_noise = 1U;
constexpr std::uint32_t k_wave_triangle = 2U;
constexpr std::uint8_t k_max_amplitude = 11U;

constexpr std::array<std::uint32_t, 2U> k_dhr12r{k_dac_dhr12r1, k_dac_dhr12r2};
constexpr std::array<std::uint32_t, 2U> k_dhr12l{k_dac_dhr12l1, k_dac_dhr12l2};
constexpr std::array<std::uint32_t, 2U> k_dhr8r{k_dac_dhr8r1, k_dac_dhr8r2};
constexpr std::array<std::uint32_t, 2U> k_dor{k_dac_dor1, k_dac_dor2};
constexpr std::array<std::uint32_t, 2U> k_sr_dmaudr{k_sr_dmaudr1, k_sr_dmaudr2};

[[nodiscard]] constexpr std::size_t index_of(dac_channel channel) noexcept
{
    return static_cast<std::size_t>(channel);
}

[[nodiscard]] constexpr bool valid_channel(dac_channel channel) noexcept
{
    return index_of(channel) < stm32_dac_driver::k_channel_count;
}

[[nodiscard]] constexpr std::uint32_t channel_shift(std::size_t index) noexcept
{
    return (index == 0U) ? 0U : k_channel2_shift;
}

// RM0385 §16.3.6 Table 103.
[[nodiscard]] constexpr std::int32_t tsel_for(dac_trigger trigger, std::uint32_t& out) noexcept
{
    switch (trigger)
    {
        case dac_trigger::tim6_trgo: out = 0U; return hal::error::k_ok;
        case dac_trigger::tim8_trgo: out = 1U; return hal::error::k_ok;
        case dac_trigger::tim7_trgo: out = 2U; return hal::error::k_ok;
        case dac_trigger::tim5_trgo: out = 3U; return hal::error::k_ok;
        case dac_trigger::tim2_trgo: out = 4U; return hal::error::k_ok;
        case dac_trigger::tim4_trgo: out = 5U; return hal::error::k_ok;
        case dac_trigger::exti9: out = 6U; return hal::error::k_ok;
        case dac_trigger::software: out = 7U; return hal::error::k_ok;
        case dac_trigger::none: out = 0U; return hal::error::k_ok;
    }
    return hal::error::k_invalid;
}

[[nodiscard]] constexpr bool is_hardware_trigger(dac_trigger trigger) noexcept
{
    return trigger != dac_trigger::none && trigger != dac_trigger::software;
}

// Returns the channel's 14-bit CR field (unshifted) without EN, or k_invalid.
[[nodiscard]] std::int32_t encode_config(const dac_channel_config& config,
                                         std::uint32_t& out_bits) noexcept
{
    out_bits = 0U;
    std::uint32_t tsel = 0U;
    if (tsel_for(config.trigger, tsel) != hal::error::k_ok)
    {
        return hal::error::k_invalid;
    }
    if (config.amplitude > k_max_amplitude)
    {
        return hal::error::k_invalid;
    }

    std::uint32_t wave = 0U;
    switch (config.wave)
    {
        case dac_wave::none:
            // MAMPx only has meaning with a wave; a non-zero value is a caller mistake.
            if (config.amplitude != 0U)
            {
                return hal::error::k_invalid;
            }
            break;
        case dac_wave::noise: wave = k_wave_noise; break;
        case dac_wave::triangle: wave = k_wave_triangle; break;
        default: return hal::error::k_invalid;
    }

    // RM0385 §16.3.8-16.3.9 notes: wave generation needs TENx = 1.
    if (wave != 0U && config.trigger == dac_trigger::none)
    {
        return hal::error::k_invalid;
    }

    std::uint32_t bits = 0U;
    if (!config.output_buffer)
    {
        bits |= k_cr_boff;
    }
    if (config.trigger != dac_trigger::none)
    {
        bits |= k_cr_ten | (tsel << k_cr_tsel_shift);
    }
    bits |= wave << k_cr_wave_shift;
    bits |= static_cast<std::uint32_t>(config.amplitude) << k_cr_mamp_shift;
    out_bits = bits;
    return hal::error::k_ok;
}

[[nodiscard]] constexpr bool value_fits(std::uint16_t value, dac_alignment alignment) noexcept
{
    switch (alignment)
    {
        case dac_alignment::right12: return value <= 0x0FFFU;
        case dac_alignment::left12: return (value & 0x000FU) == 0U;
        case dac_alignment::right8: return value <= 0x00FFU;
    }
    return false;
}

} // namespace

const stm32_dac_descriptor k_stm32f746_dac_desc{
    0x40007400U, make_clock_token(clock_domain_id::dac), 54U,   0x80U,
    true,        k_stm32f746_dac_wakeup_max_us,          1000U, 10000U};

stm32_dac_driver::stm32_dac_driver(const stm32_dac_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership, std::size_t lease_slot,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

// ── Helpers ──────────────────────────────────────────────────

bool stm32_dac_driver::env_ok() const noexcept
{
    return m_desc != nullptr && m_env != nullptr && m_env->bus != nullptr &&
           m_env->irq_guard != nullptr;
}

std::int32_t stm32_dac_driver::acquire_lease(std::size_t index) noexcept
{
    channel_state& ch = m_channels[index];
    if (m_ownership == nullptr || ch.owns_lease)
    {
        return hal::error::k_ok;
    }
    if (m_lease_slot > static_cast<std::size_t>(-1) - index)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t rc = m_ownership->acquire(m_lease_slot + index, m_owner_id, m_env->domain);
    if (rc == hal::error::k_ok)
    {
        ch.owns_lease = true;
    }
    return rc;
}

std::int32_t stm32_dac_driver::release_lease(std::size_t index) noexcept
{
    channel_state& ch = m_channels[index];
    if (m_ownership == nullptr || !ch.owns_lease)
    {
        return hal::error::k_ok;
    }
    ch.owns_lease = false;
    return m_ownership->release(m_lease_slot + index, m_owner_id);
}

std::int32_t stm32_dac_driver::ensure_clock() noexcept
{
    if (m_clock_enabled)
    {
        return hal::error::k_ok;
    }
    if (m_env->clocks != nullptr)
    {
        const std::int32_t rc = m_env->clocks->enable_peripheral(m_desc->clock_token);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    m_clock_enabled = true;
    return hal::error::k_ok;
}

std::int32_t stm32_dac_driver::release_clock_if_idle() noexcept
{
    for (const channel_state& ch : m_channels)
    {
        if (ch.configured || ch.owns_lease)
        {
            return hal::error::k_ok;
        }
    }
    if (!m_clock_enabled)
    {
        return hal::error::k_ok;
    }
    m_clock_enabled = false;
    // ES0290 §2.6.2 step 3: gating the clock is what retires a stale DMA request.
    for (channel_state& ch : m_channels)
    {
        ch.restart_pending = false;
    }
    if (m_env->clocks != nullptr)
    {
        return m_env->clocks->disable_peripheral(m_desc->clock_token);
    }
    return hal::error::k_ok;
}

void stm32_dac_driver::modify_cr(std::uint32_t clear_mask, std::uint32_t set_mask) noexcept
{
    // Both channels share DAC_CR and may belong to different driver instances.
    const core::irq_lock_guard lock(*m_env->irq_guard);
    const std::uint32_t cr = m_env->bus->read32(m_desc->base, k_dac_cr);
    m_env->bus->write32(m_desc->base, k_dac_cr, (cr & ~clear_mask) | set_mask);
}

bool stm32_dac_driver::check_and_clear_underrun(std::size_t index) noexcept
{
    const std::uint32_t flag = k_sr_dmaudr[index];
    const std::uint32_t sr = m_env->bus->read32(m_desc->base, k_dac_sr);
    if ((sr & flag) == 0U)
    {
        return false;
    }
    // rc_w1: writing only this channel's bit leaves the other channel's flag untouched.
    m_env->bus->write32(m_desc->base, k_dac_sr, flag);
    ++m_channels[index].underruns;
    return true;
}

std::int32_t stm32_dac_driver::stop_dma(std::size_t index, bool& out_underrun) noexcept
{
    channel_state& ch = m_channels[index];
    const std::uint32_t shift = channel_shift(index);

    // ES0290 §2.6.2 workaround order. Step 1 names DAC_CR, but DMAUDRx lives in DAC_SR
    // (RM0385 §16.5.14).
    out_underrun = check_and_clear_underrun(index);
    // Step 2: DMAENx (and its underrun interrupt) off before the channel is touched.
    modify_cr((k_cr_dmaen | k_cr_dmaudrie) << shift, 0U);
    // Clearing DMAENx alone leaves a pending request (ES0290 §2.6.2), so stop the channel too
    // (ENx and its trigger) and force a reconfiguration (step 4).
    modify_cr(k_cr_channel_mask << shift, 0U);

    ch.dma_enabled = false;
    ch.configured = false;
    ch.restart_pending = true;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

// ── Channel lifecycle ────────────────────────────────────────

std::int32_t stm32_dac_driver::init_channel(dac_channel channel,
                                            const dac_channel_config& config) noexcept
{
    if (!env_ok() || !valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    channel_state& ch = m_channels[index];
    if (ch.configured)
    {
        return hal::error::k_busy;
    }
    if (ch.restart_pending)
    {
        return hal::error::k_again;
    }

    std::uint32_t bits = 0U;
    if (encode_config(config, bits) != hal::error::k_ok)
    {
        return hal::error::k_invalid;
    }

    const std::int32_t lease_rc = acquire_lease(index);
    if (lease_rc != hal::error::k_ok)
    {
        return lease_rc;
    }
    const std::int32_t clk_rc = ensure_clock();
    if (clk_rc != hal::error::k_ok)
    {
        const std::int32_t rel_rc = release_lease(index);
        return (rel_rc != hal::error::k_ok) ? rel_rc : clk_rc;
    }

    const std::uint32_t shift = channel_shift(index);
    m_env->bus->clear_bus_fault();
    // RM0385 §16.3.6 note and §16.3.9 note: TSELx and MAMPx cannot change while ENx is set,
    // so the field is written with ENx clear and ENx is set by a second write.
    modify_cr(k_cr_channel_mask << shift, bits << shift);
    modify_cr(0U, k_cr_en << shift);
    if (m_env->bus->had_bus_fault())
    {
        modify_cr(k_cr_channel_mask << shift, 0U);
        const std::int32_t rel_rc = release_lease(index);
        const std::int32_t clk_off_rc = release_clock_if_idle();
        if (rel_rc != hal::error::k_ok)
        {
            return rel_rc;
        }
        return (clk_off_rc != hal::error::k_ok) ? clk_off_rc : hal::error::k_io;
    }

    // RM0385 §16.3.1 / DS10916 Table 74: the analog macrocell needs tWAKEUP after ENx.
    if (m_env->clock != nullptr && m_desc->wakeup_us != 0U)
    {
        m_env->clock->delay_us(m_desc->wakeup_us);
    }

    ch.config = config;
    ch.configured = true;
    return hal::error::k_ok;
}

std::int32_t stm32_dac_driver::deinit_channel(dac_channel channel) noexcept
{
    if (!env_ok() || !valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    channel_state& ch = m_channels[index];

    std::int32_t rc = hal::error::k_ok;
    m_env->bus->clear_bus_fault();
    if (ch.dma_enabled)
    {
        bool underrun = false;
        rc = stop_dma(index, underrun);
    }
    if (ch.configured || ch.owns_lease)
    {
        modify_cr(k_cr_channel_mask << channel_shift(index), 0U);
        if (m_env->bus->had_bus_fault() && rc == hal::error::k_ok)
        {
            rc = hal::error::k_io;
        }
    }
    ch.configured = false;

    const std::int32_t rel_rc = release_lease(index);
    if (rc == hal::error::k_ok)
    {
        rc = rel_rc;
    }
    const std::int32_t clk_rc = release_clock_if_idle();
    if (rc == hal::error::k_ok)
    {
        rc = clk_rc;
    }
    return rc;
}

bool stm32_dac_driver::is_channel_ready(dac_channel channel) const noexcept
{
    return valid_channel(channel) && m_channels[index_of(channel)].configured;
}

// ── Data path ────────────────────────────────────────────────

std::int32_t stm32_dac_driver::write(dac_channel channel, std::uint16_t value,
                                     dac_alignment alignment) noexcept
{
    if (!env_ok() || !is_channel_ready(channel) || !value_fits(value, alignment))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    std::uint32_t offset = k_dhr12r[index];
    if (alignment == dac_alignment::left12)
    {
        offset = k_dhr12l[index];
    }
    else if (alignment == dac_alignment::right8)
    {
        offset = k_dhr8r[index];
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, offset, value);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_dac_driver::write_dual(std::uint16_t value1, std::uint16_t value2,
                                          dac_alignment alignment) noexcept
{
    if (!env_ok() || !is_channel_ready(dac_channel::channel1) ||
        !is_channel_ready(dac_channel::channel2) || !value_fits(value1, alignment) ||
        !value_fits(value2, alignment))
    {
        return hal::error::k_invalid;
    }

    // RM0385 §16.5.9-16.5.11: channel2 occupies the upper half (bits 31:16) for the 12-bit
    // registers and bits 15:8 for DHR8RD.
    std::uint32_t offset = k_dac_dhr12rd;
    std::uint32_t word = (static_cast<std::uint32_t>(value2) << 16U) | value1;
    if (alignment == dac_alignment::left12)
    {
        offset = k_dac_dhr12ld;
    }
    else if (alignment == dac_alignment::right8)
    {
        offset = k_dac_dhr8rd;
        word = (static_cast<std::uint32_t>(value2) << 8U) | value1;
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, offset, word);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_dac_driver::software_trigger(dac_channel channel) noexcept
{
    if (!env_ok() || m_env->clock == nullptr || !is_channel_ready(channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    if (m_channels[index].config.trigger != dac_trigger::software)
    {
        return hal::error::k_invalid;
    }

    const std::uint32_t bit = 1U << static_cast<std::uint32_t>(index);
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_dac_swtrigr, bit);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    // RM0385 §16.5.2: SWTRIGx is cleared by hardware once DORx has been loaded.
    return core::wait_register_bits(*m_env->bus, m_desc->base, k_dac_swtrigr, bit, 0U,
                                    *m_env->clock, m_desc->timeout_us, m_desc->max_polls);
}

std::int32_t stm32_dac_driver::read_output(dac_channel channel, std::uint16_t& out_value) noexcept
{
    out_value = 0U;
    if (!env_ok() || !is_channel_ready(channel))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t dor = m_env->bus->read32(m_desc->base, k_dor[index_of(channel)]);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_value = static_cast<std::uint16_t>(dor & 0x0FFFU);
    return hal::error::k_ok;
}

// ── DMA ──────────────────────────────────────────────────────

std::int32_t stm32_dac_driver::enable_dma(dac_channel channel) noexcept
{
    if (!env_ok() || !is_channel_ready(channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    channel_state& ch = m_channels[index];
    // RM0385 §16.3.7: requests come only from external triggers, never from SWTRIG.
    if (!is_hardware_trigger(ch.config.trigger))
    {
        return hal::error::k_invalid;
    }
    if (ch.dma_enabled)
    {
        return hal::error::k_ok;
    }

    m_env->bus->clear_bus_fault();
    // A flag left from an earlier run would be misread as a fresh underrun of this transfer.
    m_env->bus->write32(m_desc->base, k_dac_sr, k_sr_dmaudr[index]);
    modify_cr(0U, (k_cr_dmaen | k_cr_dmaudrie) << channel_shift(index));
    if (m_env->bus->had_bus_fault())
    {
        modify_cr((k_cr_dmaen | k_cr_dmaudrie) << channel_shift(index), 0U);
        return hal::error::k_io;
    }
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(m_desc->underrun_irq, m_desc->irq_priority);
    }
    ch.dma_enabled = true;
    return hal::error::k_ok;
}

std::int32_t stm32_dac_driver::disable_dma(dac_channel channel, bool& out_underrun) noexcept
{
    out_underrun = false;
    if (!env_ok() || !valid_channel(channel))
    {
        return hal::error::k_invalid;
    }
    const std::size_t index = index_of(channel);
    if (!m_channels[index].dma_enabled)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    const std::int32_t rc = stop_dma(index, out_underrun);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    if (m_env->irqs != nullptr && !m_desc->irq_line_shared && !m_channels[1U - index].dma_enabled)
    {
        m_env->irqs->disable_line(m_desc->underrun_irq);
    }

    // ES0290 §2.6.2 step 3: cycle the DAC clock, possible only when the other channel is idle.
    if (m_channels[1U - index].configured || !m_clock_enabled)
    {
        return hal::error::k_ok;
    }
    if (m_env->clocks != nullptr)
    {
        const std::int32_t off_rc = m_env->clocks->disable_peripheral(m_desc->clock_token);
        if (off_rc != hal::error::k_ok)
        {
            // The clock is still on and the errata cycle did not happen: keep both facts.
            return off_rc;
        }
    }
    m_clock_enabled = false;
    for (channel_state& ch : m_channels)
    {
        ch.restart_pending = false;
    }
    // The cycle is complete. If the clock cannot be enabled again it stays gated and
    // m_clock_enabled says so; init_channel() enables it again before any register access.
    return ensure_clock();
}

bool stm32_dac_driver::is_dma_enabled(dac_channel channel) const noexcept
{
    return valid_channel(channel) && m_channels[index_of(channel)].dma_enabled;
}

std::uint32_t stm32_dac_driver::underrun_count(dac_channel channel) const noexcept
{
    return valid_channel(channel) ? m_channels[index_of(channel)].underruns : 0U;
}

// ── Interrupts ───────────────────────────────────────────────

std::int32_t stm32_dac_driver::set_underrun_callback(dac_underrun_callback_fn on_underrun,
                                                     void* arg) noexcept
{
    if (!env_ok())
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_on_underrun = on_underrun;
    m_underrun_arg = arg;
    return hal::error::k_ok;
}

bool stm32_dac_driver::handle_irq() noexcept
{
    if (!env_ok())
    {
        return false;
    }

    bool handled = false;
    for (std::size_t index = 0U; index < k_channel_count; ++index)
    {
        // Another instance may own the other channel; leave its flag alone.
        if (!m_channels[index].configured || !check_and_clear_underrun(index))
        {
            continue;
        }
        handled = true;

        dac_underrun_callback_fn cb = nullptr;
        void* arg = nullptr;
        {
            const core::irq_lock_guard lock(*m_env->irq_guard);
            cb = m_on_underrun;
            arg = m_underrun_arg;
        }
        if (cb != nullptr)
        {
            cb(arg, static_cast<dac_channel>(index));
        }
    }
    return handled;
}

} // namespace hephaestus::drivers
