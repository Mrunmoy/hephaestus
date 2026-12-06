// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/timer_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// UG585 §8.5 / B.32 Triple Timer Counter register family offsets (channel adds +4 * index).
constexpr std::uint32_t k_clk_cntrl = 0x00U;
constexpr std::uint32_t k_cnt_cntrl = 0x0CU;
constexpr std::uint32_t k_count_value = 0x18U;
constexpr std::uint32_t k_interval = 0x24U;
constexpr std::uint32_t k_match1 = 0x30U;
constexpr std::uint32_t k_isr = 0x54U;
constexpr std::uint32_t k_ier = 0x60U;

constexpr std::uint32_t k_clk_ps_en = 1U << 0U;
constexpr std::uint32_t k_cnt_dis = 1U << 0U;
constexpr std::uint32_t k_cnt_int = 1U << 1U;
constexpr std::uint32_t k_cnt_match = 1U << 3U;
constexpr std::uint32_t k_cnt_rst = 1U << 4U;
constexpr std::uint32_t k_cnt_en_wave = 1U << 5U;  // 1 = disable wave out (active low bit!)
constexpr std::uint32_t k_cnt_wave_pol = 1U << 6U; // 1 = invert waveform output

constexpr std::uint32_t k_ixr_interval = 1U << 0U;

[[nodiscard]] bool is_valid_id(hal::timer_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < hal::k_timer_count;
}

[[nodiscard]] std::uint32_t chan_offset(const zynq_ttc_channel_desc& ch,
                                        std::uint32_t family) noexcept
{
    return family + static_cast<std::uint32_t>(ch.channel_index) * 4U;
}

[[nodiscard]] std::uint32_t encode_clk_cntrl(std::uint16_t prescaler) noexcept
{
    if (prescaler == 0U)
    {
        return 0U;
    }

    const std::uint32_t want = static_cast<std::uint32_t>(prescaler) + 1U;
    std::uint32_t best_n = 0U;
    std::uint32_t best_diff = 0xFFFFFFFFU;
    for (std::uint32_t n = 0U; n < 16U; ++n)
    {
        const std::uint32_t div = 1U << (n + 1U);
        const std::uint32_t diff = (div > want) ? (div - want) : (want - div);
        if (diff < best_diff)
        {
            best_diff = diff;
            best_n = n;
        }
    }
    return k_clk_ps_en | ((best_n & 0xFU) << 1U);
}

void stop_channel_hw(core::mmio_bus& bus, const zynq_ttc_channel_desc& ch) noexcept
{
    bus.write32(ch.block_base, chan_offset(ch, k_cnt_cntrl), k_cnt_dis | k_cnt_en_wave);
    bus.write32(ch.block_base, chan_offset(ch, k_ier), 0U);
    bus.read_discard32(ch.block_base, chan_offset(ch, k_isr)); // clear-on-read
}
} // namespace

const zynq_ttc_descriptor k_zynq7000_ttc_desc{{{
    {0xF8001000U, 0U, 42U, clock_token_timer(hal::timer_id::tim2)},
    {0xF8001000U, 1U, 43U, clock_token_timer(hal::timer_id::tim3)},
    {0xF8001000U, 2U, 44U, clock_token_timer(hal::timer_id::tim4)},
    {0xF8002000U, 0U, 69U, clock_token_timer(hal::timer_id::tim5)},
    {0xF8002000U, 1U, 70U, clock_token_timer(hal::timer_id::tim6)},
    {0xF8002000U, 2U, 71U, clock_token_timer(hal::timer_id::tim7)},
}}};

zynq_ttc_driver::zynq_ttc_driver(const zynq_ttc_descriptor& desc, core::environment& env,
                                 core::ownership_registry* ownership,
                                 std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t zynq_ttc_driver::acquire_timer(hal::timer_id id) noexcept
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

std::int32_t zynq_ttc_driver::init(const hal::timer_config& config) noexcept
{
    const std::int32_t lease = acquire_timer(config.id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }
    if (config.period > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }

    const std::size_t idx = static_cast<std::size_t>(config.id);
    const auto& ch = m_desc->instances[idx];

    m_env->bus->clear_bus_fault();
    stop_channel_hw(*m_env->bus, ch);

    m_env->bus->write32(ch.block_base, chan_offset(ch, k_clk_cntrl),
                        encode_clk_cntrl(config.prescaler));
    const std::uint32_t period = config.period;
    const bool interval_mode = (period != 0U && period != 0xFFFFU);
    m_state[idx].one_pulse = config.one_pulse;
    m_state[idx].interval_mode = interval_mode;

    m_env->bus->write32(ch.block_base, chan_offset(ch, k_interval), period);
    std::uint32_t cnt = k_cnt_dis | k_cnt_en_wave;
    if (interval_mode)
    {
        cnt |= k_cnt_int;
    }
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_cnt_cntrl), cnt);

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    m_state[idx].initialized = true;
    return hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::deinit(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    std::int32_t rc = stop(id);
    const std::size_t idx = static_cast<std::size_t>(id);
    m_state[idx].initialized = false;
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

std::int32_t zynq_ttc_driver::start(hal::timer_id id, hal::timer_callback_fn callback,
                                    void* arg) noexcept
{
    const std::int32_t lease = acquire_timer(id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& ch = m_desc->instances[idx];
    m_env->bus->clear_bus_fault();

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_state[idx].callback = callback;
        m_state[idx].arg = arg;

        std::uint32_t cnt = m_env->bus->read32(ch.block_base, chan_offset(ch, k_cnt_cntrl));
        cnt |= k_cnt_rst;
        if (m_state[idx].interval_mode)
        {
            cnt |= k_cnt_int;
        }
        cnt &= ~k_cnt_dis;
        m_env->bus->write32(ch.block_base, chan_offset(ch, k_cnt_cntrl), cnt);

        if (callback != nullptr)
        {
            m_env->bus->write32(ch.block_base, chan_offset(ch, k_ier), k_ixr_interval);
            if (m_env->irqs != nullptr)
            {
                m_env->irqs->enable_line(ch.irq_id, 0xA0U);
            }
        }
        else
        {
            m_env->bus->write32(ch.block_base, chan_offset(ch, k_ier), 0U);
        }
    }

    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::stop(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& ch = m_desc->instances[idx];
    m_env->bus->clear_bus_fault();

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        stop_channel_hw(*m_env->bus, ch);
        if (m_env->irqs != nullptr)
        {
            m_env->irqs->disable_line(ch.irq_id);
        }
        m_state[idx].callback = nullptr;
        m_state[idx].arg = nullptr;
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::get_count(hal::timer_id id, std::uint32_t& out_count) const noexcept
{
    out_count = 0U;
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    out_count = m_env->bus->read32(ch.block_base, chan_offset(ch, k_count_value)) & 0xFFFFU;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::reset_count(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(ch.block_base, chan_offset(ch, k_cnt_cntrl), k_cnt_rst);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::set_period(hal::timer_id id, std::uint32_t period) noexcept
{
    if (!is_valid_id(id) || period > 0xFFFFU || m_desc == nullptr || m_env == nullptr ||
        m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& ch = m_desc->instances[idx];
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_interval), period);
    m_state[idx].interval_mode = (period != 0U && period != 0xFFFFU);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::set_prescaler(hal::timer_id id, std::uint16_t prescaler) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_clk_cntrl), encode_clk_cntrl(prescaler));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::pwm_init(const hal::pwm_config& config) noexcept
{
    if (!is_valid_id(config.id) || config.period > 0xFFFFU || config.duty > 0xFFFFU ||
        config.channel != hal::timer_channel::ch1)
    {
        return hal::error::k_invalid;
    }

    const std::int32_t lease = acquire_timer(config.id);
    if (lease != hal::error::k_ok)
    {
        return lease;
    }

    const std::size_t idx = static_cast<std::size_t>(config.id);
    const auto& ch = m_desc->instances[idx];

    m_env->bus->clear_bus_fault();
    stop_channel_hw(*m_env->bus, ch);
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_clk_cntrl),
                        encode_clk_cntrl(config.prescaler));
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_interval), config.period);
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_match1), config.duty);

    std::uint32_t cnt = k_cnt_dis | k_cnt_int | k_cnt_match;
    if (!config.active_high)
    {
        cnt |= k_cnt_wave_pol;
    }
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_cnt_cntrl), cnt);
    m_state[idx].interval_mode = (config.period != 0U && config.period != 0xFFFFU);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::pwm_start(hal::timer_id id, hal::timer_channel channel) noexcept
{
    if (!is_valid_id(id) || channel != hal::timer_channel::ch1)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->modify32(ch.block_base, chan_offset(ch, k_cnt_cntrl), k_cnt_dis | k_cnt_en_wave,
                         k_cnt_rst);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::pwm_stop(hal::timer_id id, hal::timer_channel channel) noexcept
{
    if (!is_valid_id(id) || channel != hal::timer_channel::ch1)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(ch.block_base, chan_offset(ch, k_cnt_cntrl), k_cnt_dis | k_cnt_en_wave);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::pwm_set_duty(hal::timer_id id, hal::timer_channel channel,
                                           std::uint32_t duty) noexcept
{
    if (!is_valid_id(id) || channel != hal::timer_channel::ch1 || duty > 0xFFFFU)
    {
        return hal::error::k_invalid;
    }
    const auto& ch = m_desc->instances[static_cast<std::size_t>(id)];
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_match1), duty);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t zynq_ttc_driver::delay_us(hal::timer_id delay_timer, std::uint32_t us,
                                       std::uint32_t max_stall_polls) noexcept
{
    if (us == 0U)
    {
        return hal::error::k_ok;
    }
    if (!is_valid_id(delay_timer) || m_desc == nullptr || m_env == nullptr ||
        m_env->bus == nullptr || m_env->clocks == nullptr || max_stall_polls == 0U)
    {
        return hal::error::k_invalid;
    }

    const auto& ch = m_desc->instances[static_cast<std::size_t>(delay_timer)];
    const std::uint32_t cpu1x_hz = m_env->clocks->peripheral_clock_hz(ch.clock_token);
    const std::uint32_t tick_hz = cpu1x_hz / 128U;
    if (tick_hz == 0U)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    stop_channel_hw(*m_env->bus, ch);
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_clk_cntrl), k_clk_ps_en | (6U << 1U));
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_interval), 0xFFFFU);
    m_env->bus->write32(ch.block_base, chan_offset(ch, k_cnt_cntrl), k_cnt_rst | k_cnt_en_wave);

    std::uint64_t ticks = (static_cast<std::uint64_t>(us) * tick_hz) / 1000000ULL;
    if (ticks == 0ULL)
    {
        ticks = 1ULL;
    }

    while (ticks > 0ULL)
    {
        const std::uint32_t chunk =
            (ticks > 0x8000ULL) ? 0x8000U : static_cast<std::uint32_t>(ticks);
        const std::uint32_t start =
            m_env->bus->read32(ch.block_base, chan_offset(ch, k_count_value)) & 0xFFFFU;
        std::uint32_t last = start;
        std::uint32_t stale_polls = 0U;

        while (true)
        {
            const std::uint32_t now =
                m_env->bus->read32(ch.block_base, chan_offset(ch, k_count_value)) & 0xFFFFU;
            if (m_env->bus->had_bus_fault())
            {
                stop_channel_hw(*m_env->bus, ch);
                return hal::error::k_io;
            }
            const std::uint16_t delta = static_cast<std::uint16_t>(now - start);
            if (delta >= chunk)
            {
                break;
            }
            if (now == last)
            {
                ++stale_polls;
                if (stale_polls >= max_stall_polls)
                {
                    stop_channel_hw(*m_env->bus, ch);
                    return hal::error::k_timed_out;
                }
            }
            else
            {
                last = now;
                stale_polls = 0U;
            }
        }
        ticks -= chunk;
    }

    stop_channel_hw(*m_env->bus, ch);
    return hal::error::k_ok;
}

bool zynq_ttc_driver::handle_irq(hal::timer_id id) noexcept
{
    if (!is_valid_id(id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return false;
    }

    const std::size_t idx = static_cast<std::size_t>(id);
    const auto& ch = m_desc->instances[idx];
    const std::uint32_t status = m_env->bus->read32(ch.block_base, chan_offset(ch, k_isr));
    if ((status & k_ixr_interval) == 0U)
    {
        return false;
    }

    hal::timer_callback_fn cb = nullptr;
    void* arg = nullptr;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cb = m_state[idx].callback;
        arg = m_state[idx].arg;
        if (m_state[idx].one_pulse)
        {
            stop_channel_hw(*m_env->bus, ch);
            if (m_env->irqs != nullptr)
            {
                m_env->irqs->disable_line(ch.irq_id);
            }
            m_state[idx].callback = nullptr;
            m_state[idx].arg = nullptr;
        }
    }
    if (cb != nullptr)
    {
        cb(arg);
    }
    return true;
}

bool zynq_ttc_driver::handle_irq_by_id(std::uint32_t irq_id) noexcept
{
    if (m_desc == nullptr)
    {
        return false;
    }
    for (std::size_t i = 0U; i < hal::k_timer_count; ++i)
    {
        if (m_desc->instances[i].irq_id == irq_id)
        {
            return handle_irq(static_cast<hal::timer_id>(i));
        }
    }
    return false;
}

} // namespace hephaestus::drivers
