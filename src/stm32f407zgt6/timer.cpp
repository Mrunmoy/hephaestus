// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 Timer driver
//
// Supports basic timers (TIM6, TIM7) and general-purpose timers (TIM2-TIM5).
// TIM2/TIM5 have 32-bit counters; TIM3/TIM4/TIM6/TIM7 are 16-bit.
// All timers in scope are on APB1 (timer clock = 84 MHz on F407, 60 MHz on F207).
//
// Register reference: RM0090 Section 18

#include "hephaestus/hal/timer.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
// Timer base addresses (RM0090 Table 1)
constexpr std::uint32_t k_timer_base[] = {
    0x40000000, // TIM2
    0x40000400, // TIM3
    0x40000800, // TIM4
    0x40000C00, // TIM5
    0x40001000, // TIM6
    0x40001400, // TIM7
};

// Register offsets
constexpr std::uint32_t k_cr1 = 0x00;
constexpr std::uint32_t k_cr2 = 0x04;
constexpr std::uint32_t k_dier = 0x0C;
constexpr std::uint32_t k_sr = 0x10;
constexpr std::uint32_t k_egr = 0x14;
constexpr std::uint32_t k_ccmr1 = 0x18;
constexpr std::uint32_t k_ccmr2 = 0x1C;
constexpr std::uint32_t k_ccer = 0x20;
constexpr std::uint32_t k_cnt = 0x24;
constexpr std::uint32_t k_psc = 0x28;
constexpr std::uint32_t k_arr = 0x2C;
constexpr std::uint32_t k_ccr1 = 0x34;

// CR1 bits
constexpr std::uint32_t k_cr1_cen = (1U << 0);
constexpr std::uint32_t k_cr1_urs = (1U << 2);
constexpr std::uint32_t k_cr1_opm = (1U << 3);
constexpr std::uint32_t k_cr1_arpe = (1U << 7);

// DIER bits
constexpr std::uint32_t k_dier_uie = (1U << 0);

// EGR bits
constexpr std::uint32_t k_egr_ug = (1U << 0);

// NVIC
constexpr std::uint32_t k_nvic_iser = 0xE000E100;
constexpr std::uint32_t k_nvic_icer = 0xE000E180;

// NVIC IRQ numbers for TIM2-TIM7
constexpr std::uint8_t k_timer_irq[] = {
    28, // TIM2
    29, // TIM3
    30, // TIM4
    50, // TIM5
    54, // TIM6 (shared with DAC)
    55, // TIM7
};

// RCC
constexpr std::uint32_t k_rcc_base = 0x40023800;
constexpr std::uint32_t k_rcc_apb1enr = 0x40;

// APB1ENR bits for TIM2-TIM7 are bits 0-5
constexpr std::uint8_t k_timer_rcc_bit[] = {0, 1, 2, 3, 4, 5};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint32_t disable_irq()
{
    std::uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

void restore_irq(std::uint32_t primask)
{
    __asm volatile("msr primask, %0" ::"r"(primask) : "memory");
}

void nvic_enable_irq(std::uint8_t irqn)
{
    reg(k_nvic_iser + (irqn / 32) * 4) = 1U << (irqn % 32);
}

void nvic_disable_irq(std::uint8_t irqn)
{
    reg(k_nvic_icer + (irqn / 32) * 4) = 1U << (irqn % 32);
}

bool is_valid_timer_id(::hephaestus::hal::timer_id id)
{
    return static_cast<std::uint8_t>(id) < ::hephaestus::hal::k_timer_count;
}

std::uint32_t timer_base(::hephaestus::hal::timer_id id)
{
    return k_timer_base[static_cast<std::uint8_t>(id)];
}

struct timer_state
{
    ::hephaestus::hal::timer_callback_fn callback = nullptr;
    void* arg = nullptr;
};

timer_state s_timer_state[::hephaestus::hal::k_timer_count];

// CCRx register offset: CCR1 + channel * 4
std::uint32_t ccr_offset(::hephaestus::hal::timer_channel ch)
{
    return k_ccr1 + static_cast<std::uint32_t>(ch) * 4;
}

// CCMR register offset and bit shift for a channel
// Ch1/Ch2 -> CCMR1, Ch3/Ch4 -> CCMR2
// Ch1/Ch3 -> bits 3-6, Ch2/Ch4 -> bits 11-14
void ccmr_config(std::uint32_t base, ::hephaestus::hal::timer_channel ch)
{
    std::uint8_t ch_idx = static_cast<std::uint8_t>(ch);
    std::uint32_t ccmr_off = (ch_idx < 2) ? k_ccmr1 : k_ccmr2;
    std::uint32_t shift = ((ch_idx & 1) == 0) ? 0 : 8;

    // OCxM = 110 (PWM mode 1) at bits [6:4] or [14:12]
    // OCxPE = 1 (preload enable) at bit 3 or 11
    std::uint32_t val = reg(base + ccmr_off);
    val &= ~(0xFFU << shift);
    val |= (0x68U << shift); // OC1M=110 (bits 6:4) + OC1PE=1 (bit 3) = 0b01101000
    reg(base + ccmr_off) = val;
}

void handle_timer_irq(std::uint8_t idx)
{
    std::uint32_t base = k_timer_base[idx];
    std::uint32_t sr = reg(base + k_sr);

    if (sr & 1U)
    {
        // Clear UIF by writing 0 to it (rc_w0)
        reg(base + k_sr) = ~1U;

        timer_state& st = s_timer_state[idx];
        if (st.callback)
        {
            st.callback(st.arg);
        }
    }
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

    std::uint32_t base = timer_base(config.id);

    // Disable counter
    reg(base + k_cr1) &= ~k_cr1_cen;

    // Set prescaler and auto-reload
    reg(base + k_psc) = config.prescaler;
    reg(base + k_arr) = config.period;

    // Configure CR1: URS (overflow-only updates)
    std::uint32_t cr1 = k_cr1_urs;
    if (config.auto_reload)
    {
        cr1 |= k_cr1_arpe;
    }
    if (config.one_pulse)
    {
        cr1 |= k_cr1_opm;
    }
    reg(base + k_cr1) = cr1;

    // Generate update event to load shadow registers
    reg(base + k_egr) = k_egr_ug;

    // Clear update interrupt flag (UG sets UIF)
    reg(base + k_sr) = ~1U;
}

void timer_start(timer_id id, timer_callback_fn callback, void* arg)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = timer_base(id);

    std::uint32_t saved = disable_irq();

    // Store callback
    s_timer_state[idx].callback = callback;
    s_timer_state[idx].arg = arg;

    if (callback)
    {
        // Enable update interrupt
        reg(base + k_dier) |= k_dier_uie;
        nvic_enable_irq(k_timer_irq[idx]);
    }

    // Start counter
    reg(base + k_cr1) |= k_cr1_cen;

    restore_irq(saved);
}

void timer_stop(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = timer_base(id);

    std::uint32_t saved = disable_irq();

    // Stop counter
    reg(base + k_cr1) &= ~k_cr1_cen;

    // Disable update interrupt
    reg(base + k_dier) &= ~k_dier_uie;
    nvic_disable_irq(k_timer_irq[idx]);

    // Clear callback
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
    return reg(timer_base(id) + k_cnt);
}

void timer_set_count(timer_id id, std::uint32_t count)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    reg(timer_base(id) + k_cnt) = count;
}

void timer_set_period(timer_id id, std::uint32_t period)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    reg(timer_base(id) + k_arr) = period;
}

void timer_set_prescaler(timer_id id, std::uint16_t prescaler)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }
    reg(timer_base(id) + k_psc) = prescaler;
}

void timer_set_trgo(timer_id id, timer_trgo mode)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    // RM0090 §18.3.3: TIMx_CR2.MMS[2:0] at bits 6:4.
    constexpr std::uint32_t k_cr2_mms = 4;
    std::uint32_t base = timer_base(id);
    std::uint32_t cr2 = reg(base + k_cr2);
    cr2 &= ~(0x7U << k_cr2_mms);
    cr2 |= (static_cast<std::uint32_t>(mode) & 0x7U) << k_cr2_mms;
    reg(base + k_cr2) = cr2;
}

void timer_pwm_init(const pwm_config& config)
{
    if (!is_valid_timer_id(config.id))
    {
        return;
    }

    std::uint32_t base = timer_base(config.id);
    std::uint8_t ch_idx = static_cast<std::uint8_t>(config.channel);

    // Disable counter
    reg(base + k_cr1) &= ~k_cr1_cen;

    // Set prescaler and period
    reg(base + k_psc) = config.prescaler;
    reg(base + k_arr) = config.period;

    // Configure output compare mode (PWM mode 1 + preload)
    ccmr_config(base, config.channel);

    // Set duty cycle
    reg(base + ccr_offset(config.channel)) = config.duty;

    // Configure polarity and enable output
    std::uint32_t ccer = reg(base + k_ccer);
    std::uint32_t cc_bit = ch_idx * 4; // CC1E at bit 0, CC2E at bit 4, etc.
    ccer |= (1U << cc_bit);            // CCxE = 1 (enable output)
    if (!config.active_high)
    {
        ccer |= (1U << (cc_bit + 1)); // CCxP = 1 (active low)
    }
    else
    {
        ccer &= ~(1U << (cc_bit + 1)); // CCxP = 0 (active high)
    }
    reg(base + k_ccer) = ccer;

    // Enable auto-reload preload
    reg(base + k_cr1) |= k_cr1_arpe;

    // Generate update event to load shadow registers
    reg(base + k_egr) = k_egr_ug;

    // Clear UIF
    reg(base + k_sr) = ~1U;
}

void timer_pwm_start(timer_id id, timer_channel channel)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint32_t base = timer_base(id);
    std::uint8_t ch_idx = static_cast<std::uint8_t>(channel);

    // Enable channel output
    reg(base + k_ccer) |= (1U << (ch_idx * 4));

    // Start counter
    reg(base + k_cr1) |= k_cr1_cen;
}

void timer_pwm_stop(timer_id id, timer_channel channel)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint32_t base = timer_base(id);
    std::uint8_t ch_idx = static_cast<std::uint8_t>(channel);

    // Disable channel output
    reg(base + k_ccer) &= ~(1U << (ch_idx * 4));
}

void timer_pwm_set_duty(timer_id id, timer_channel channel, std::uint32_t duty)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    reg(timer_base(id) + ccr_offset(channel)) = duty;
}

// ── delay ────────────────────────────────────────────────────
void timer_delay_us(std::uint32_t us)
{
    if (us == 0)
    {
        return;
    }

    // Uses TIM7 as a free-running 1 MHz counter.
    // Caller must have already called rcc_enable_timer_clock(Tim7) and
    // timer_init with PSC = (timer_clock_MHz - 1), ARR = 0xFFFF.
    constexpr std::uint32_t k_max_chunk = 65000;
    std::uint32_t base = timer_base(timer_id::tim7);

    while (us > 0)
    {
        std::uint32_t chunk = (us > k_max_chunk) ? k_max_chunk : us;
        reg(base + k_cnt) = 0;

        // Start counter if not already running
        reg(base + k_cr1) |= k_cr1_cen;

        while (reg(base + k_cnt) < chunk)
        {
            // Busy wait
        }

        us -= chunk;
    }
}

void rcc_enable_timer_clock(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_apb1enr) |= (1U << k_timer_rcc_bit[static_cast<std::uint8_t>(id)]);
    restore_irq(saved);
}

void rcc_disable_timer_clock(timer_id id)
{
    if (!is_valid_timer_id(id))
    {
        return;
    }

    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << k_timer_rcc_bit[static_cast<std::uint8_t>(id)]);
    restore_irq(saved);
}

} // namespace hal
} // namespace hephaestus

// ISR handlers
extern "C" void tim2_irq_handler()
{
    handle_timer_irq(0);
}
extern "C" void tim3_irq_handler()
{
    handle_timer_irq(1);
}
extern "C" void tim4_irq_handler()
{
    handle_timer_irq(2);
}
extern "C" void tim5_irq_handler()
{
    handle_timer_irq(3);
}
extern "C" void tim6_dac_irq_handler()
{
    handle_timer_irq(4);
}
extern "C" void tim7_irq_handler()
{
    handle_timer_irq(5);
}
