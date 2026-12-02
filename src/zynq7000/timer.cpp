// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 Triple Timer Counter (TTC) driver.
//
// Maps timer_id Tim2-Tim7 onto TTC0/TTC1 channels (UG585 Ch. 8.5).
// Counters are 16-bit. PWM APIs remain no-ops (wave/MIO deferred).
// Interval IRQs are dispatched from context_switch.s via TtcIrq_Handler.

#include "hephaestus/hal/timer.hpp"

#include "hephaestus/hal/irq_adapter.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_ttc0_base = 0xF8001000;
constexpr std::uint32_t k_ttc1_base = 0xF8002000;

// Per-timer register family bases (timer index adds +4).
constexpr std::uint32_t k_clk_cntrl = 0x00;
constexpr std::uint32_t k_cnt_cntrl = 0x0C;
constexpr std::uint32_t k_count_value = 0x18;
constexpr std::uint32_t k_interval = 0x24;
constexpr std::uint32_t k_isr = 0x54;
constexpr std::uint32_t k_ier = 0x60;

constexpr std::uint32_t k_clk_ps_en = 1u << 0;
constexpr std::uint32_t k_cnt_dis = 1u << 0;
constexpr std::uint32_t k_cnt_int = 1u << 1;
constexpr std::uint32_t k_cnt_rst = 1u << 4;
constexpr std::uint32_t k_cnt_en_wave = 1u << 5;

constexpr std::uint32_t k_ixr_interval = 1u << 0;

// CPU_1x ≈ system_core_clock / 6 on Zynq (650 MHz -> ~108.3 MHz).
constexpr std::uint32_t k_cpu1x_hz = 108333333u;

struct timer_map
{
    std::uint32_t block_base;
    std::uint8_t index; // 0..2
    std::uint8_t irq_id;
};

constexpr timer_map k_map[::hephaestus::hal::k_timer_count] = {
    {k_ttc0_base, 0, 42}, // Tim2
    {k_ttc0_base, 1, 43}, // Tim3
    {k_ttc0_base, 2, 44}, // Tim4
    {k_ttc1_base, 0, 69}, // Tim5
    {k_ttc1_base, 1, 70}, // Tim6
    {k_ttc1_base, 2, 71}, // Tim7
};

struct timer_state
{
    ::hephaestus::hal::timer_callback_fn callback = nullptr;
    void* arg = nullptr;
    bool one_pulse = false;
    bool interval_mode = false;
};

timer_state s_timer_state[::hephaestus::hal::k_timer_count];

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool is_valid_timer_id(::hephaestus::hal::timer_id id)
{
    return static_cast<std::uint8_t>(id) < ::hephaestus::hal::k_timer_count;
}

std::uint32_t chan_reg(const timer_map& m, std::uint32_t family)
{
    return m.block_base + family + static_cast<std::uint32_t>(m.index) * 4u;
}

std::uint32_t disable_irq()
{
    return ::hephaestus::hal::irq_adapter_disable();
}

void restore_irq(std::uint32_t cookie)
{
    ::hephaestus::hal::irq_adapter_restore(cookie);
}

// Map STM32-style (prescaler+1) divider onto TTC 2^(N+1) when possible.
std::uint32_t encode_clk_cntrl(std::uint16_t prescaler)
{
    if (prescaler == 0)
    {
        return 0;
    }

    const std::uint32_t want = static_cast<std::uint32_t>(prescaler) + 1u;
    std::uint32_t best_n = 0;
    std::uint32_t best_diff = 0xFFFFFFFFu;
    for (std::uint32_t n = 0; n < 16; ++n)
    {
        const std::uint32_t div = 1u << (n + 1u);
        const std::uint32_t diff = (div > want) ? (div - want) : (want - div);
        if (diff < best_diff)
        {
            best_diff = diff;
            best_n = n;
        }
    }
    return k_clk_ps_en | ((best_n & 0xFu) << 1);
}

int map_irq_to_index(std::uint32_t irq_id)
{
    for (std::uint32_t i = 0; i < ::hephaestus::hal::k_timer_count; ++i)
    {
        if (k_map[i].irq_id == irq_id)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}

void stop_counter(const timer_map& m)
{
    reg(chan_reg(m, k_cnt_cntrl)) = k_cnt_dis | k_cnt_en_wave;
    reg(chan_reg(m, k_ier)) = 0;
    [[maybe_unused]] const std::uint32_t cleared = reg(chan_reg(m, k_isr)); // clear-on-read
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── counting ─────────────────────────────────────────────────
void timer_init(const timer_config& config)
{
    if (!is_valid_timer_id(config.id))
    {
        return;
    }

    const std::uint8_t idx = static_cast<std::uint8_t>(config.id);
    const timer_map& m = k_map[idx];

    stop_counter(m);

    reg(chan_reg(m, k_clk_cntrl)) = encode_clk_cntrl(config.prescaler);

    std::uint32_t period = config.period;
    if (period > 0xFFFFu)
    {
        period = 0xFFFFu;
    }

    const bool interval_mode = (period != 0 && period != 0xFFFFu);
    s_timer_state[idx].one_pulse = config.one_pulse;
    s_timer_state[idx].interval_mode = interval_mode;

    reg(chan_reg(m, k_interval)) = period;

    // Disabled, optional interval mode; wave output left off.
    std::uint32_t cnt = k_cnt_dis | k_cnt_en_wave;
    if (interval_mode)
    {
        cnt |= k_cnt_int;
    }
    reg(chan_reg(m, k_cnt_cntrl)) = cnt;
}

void timer_start(timer_id id, timer_callback_fn callback, void* arg)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    const std::uint8_t idx = static_cast<std::uint8_t>(id);
    const timer_map& m = k_map[idx];

    std::uint32_t saved = disable_irq();

    s_timer_state[idx].callback = callback;
    s_timer_state[idx].arg = arg;

    // Reset counter then enable (clear DIS).
    std::uint32_t cnt = reg(chan_reg(m, k_cnt_cntrl));
    cnt |= k_cnt_rst;
    if (s_timer_state[idx].interval_mode)
    {
        cnt |= k_cnt_int;
    }
    cnt &= ~k_cnt_dis;
    reg(chan_reg(m, k_cnt_cntrl)) = cnt;

    if (callback)
    {
        reg(chan_reg(m, k_ier)) = k_ixr_interval;
        ::hephaestus::hal::irq_adapter_line_enable(m.irq_id, 0xA0u);
    }
    else
    {
        reg(chan_reg(m, k_ier)) = 0;
    }

    restore_irq(saved);
}

void timer_stop(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    const std::uint8_t idx = static_cast<std::uint8_t>(id);
    const timer_map& m = k_map[idx];

    std::uint32_t saved = disable_irq();

    stop_counter(m);
    ::hephaestus::hal::irq_adapter_line_disable(m.irq_id);
    s_timer_state[idx].callback = nullptr;
    s_timer_state[idx].arg = nullptr;

    restore_irq(saved);
}

std::uint32_t timer_get_count(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return 0;
    }
    const timer_map& m = k_map[static_cast<std::uint8_t>(id)];
    return reg(chan_reg(m, k_count_value)) & 0xFFFFu;
}

void timer_set_count(timer_id id, std::uint32_t /* count */)
{
    // Counter_Value is read-only; reset via CNT_CNTRL.RST.
    if (!is_valid_timer_id(id))
    {
        return;
    }
    const timer_map& m = k_map[static_cast<std::uint8_t>(id)];
    reg(chan_reg(m, k_cnt_cntrl)) |= k_cnt_rst;
}

void timer_set_period(timer_id id, std::uint32_t period)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    if (period > 0xFFFFu)
    {
        period = 0xFFFFu;
    }
    const std::uint8_t idx = static_cast<std::uint8_t>(id);
    const timer_map& m = k_map[idx];
    reg(chan_reg(m, k_interval)) = period;
    s_timer_state[idx].interval_mode = (period != 0 && period != 0xFFFFu);
}

void timer_set_prescaler(timer_id id, std::uint16_t prescaler)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    const timer_map& m = k_map[static_cast<std::uint8_t>(id)];
    reg(chan_reg(m, k_clk_cntrl)) = encode_clk_cntrl(prescaler);
}

void timer_set_trgo(timer_id /* id */, timer_trgo /* mode */) {}

// ── pwm ──────────────────────────────────────────────────────
void timer_pwm_init(const pwm_config& /* config */) {}
void timer_pwm_start(timer_id /* id */, timer_channel /* channel */) {}
void timer_pwm_stop(timer_id /* id */, timer_channel /* channel */) {}
void timer_pwm_set_duty(timer_id /* id */, timer_channel /* channel */, std::uint32_t /* duty */) {}

// ── delay ────────────────────────────────────────────────────
void timer_delay_us(std::uint32_t us)
{
    // Use Tim7 as a free-running ~1 MHz counter (CPU_1x / 128 ≈ 0.85 MHz).
    // Accept ~15% error vs STM32 TIM7 path; good enough for bring-up.
    constexpr timer_id k_delay_id = timer_id::tim7;
    const timer_map& m = k_map[static_cast<std::uint8_t>(k_delay_id)];

    stop_counter(m);

    // PS_VAL=6 -> divide by 2^7 = 128
    reg(chan_reg(m, k_clk_cntrl)) = k_clk_ps_en | (6u << 1);
    reg(chan_reg(m, k_interval)) = 0xFFFFu;
    reg(chan_reg(m, k_cnt_cntrl)) = k_cnt_rst | k_cnt_en_wave; // overflow mode, running

    // ticks ≈ us * (CPU_1x/128) / 1e6
    constexpr std::uint32_t k_tick_hz = k_cpu1x_hz / 128u;
    std::uint64_t ticks = (static_cast<std::uint64_t>(us) * k_tick_hz) / 1000000u;
    if (ticks == 0)
    {
        ticks = 1;
    }

    while (ticks > 0)
    {
        const std::uint32_t chunk = (ticks > 0x8000u) ? 0x8000u : static_cast<std::uint32_t>(ticks);
        const std::uint32_t start = reg(chan_reg(m, k_count_value)) & 0xFFFFu;
        while (true)
        {
            const std::uint32_t now = reg(chan_reg(m, k_count_value)) & 0xFFFFu;
            const std::uint16_t delta = static_cast<std::uint16_t>(now - start);
            if (delta >= chunk)
            {
                break;
            }
        }
        ticks -= chunk;
    }

    stop_counter(m);
}

// ── clock ────────────────────────────────────────────────────
void rcc_enable_timer_clock(timer_id /* id */) {}
void rcc_disable_timer_clock(timer_id /* id */) {}
} // namespace hal
} // namespace hephaestus

// Called from Cortex-A9 IRQ_Handler for TTC SPIs.
extern "C" void ttc_irq_handler(std::uint32_t irq_id)
{
    const int idx = map_irq_to_index(irq_id);
    if (idx < 0)
    {
        return;
    }

    const timer_map& m = k_map[static_cast<std::uint32_t>(idx)];
    const std::uint32_t status = reg(chan_reg(m, k_isr)); // clear-on-read

    if ((status & k_ixr_interval) == 0)
    {
        return;
    }

    timer_state& st = s_timer_state[idx];
    if (st.one_pulse)
    {
        stop_counter(m);
        ::hephaestus::hal::irq_adapter_line_disable(m.irq_id);
    }

    if (st.callback)
    {
        st.callback(st.arg);
    }
}
