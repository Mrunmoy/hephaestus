// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/uart.hpp"

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_usart1_base = 0x40011000;
constexpr std::uint32_t k_usart2_base = 0x40004400;
constexpr std::uint32_t k_usart3_base = 0x40004800;
constexpr std::uint32_t k_uart4_base = 0x40004C00;
constexpr std::uint32_t k_uart5_base = 0x40005000;
constexpr std::uint32_t k_usart6_base = 0x40011400;

// H7 USART v2 offsets (not the F4 SR/DR map).
constexpr std::uint32_t k_cr1 = 0x00;
constexpr std::uint32_t k_cr2 = 0x04;
constexpr std::uint32_t k_cr3 = 0x08;
constexpr std::uint32_t k_brr = 0x0C;
constexpr std::uint32_t k_isr = 0x1C;
constexpr std::uint32_t k_icr = 0x20;
constexpr std::uint32_t k_rdr = 0x24;
constexpr std::uint32_t k_tdr = 0x28;

constexpr std::uint32_t k_cr1_ue = 1U << 0;
constexpr std::uint32_t k_cr1_re = 1U << 2;
constexpr std::uint32_t k_cr1_te = 1U << 3;
constexpr std::uint32_t k_cr1_rxneie = 1U << 5;

constexpr std::uint32_t k_isr_ore = 1U << 3;
constexpr std::uint32_t k_isr_rxne = 1U << 5;
constexpr std::uint32_t k_isr_txe = 1U << 7;

constexpr std::uint32_t k_nvic_iser = 0xE000E100;
constexpr std::uint32_t k_nvic_icer = 0xE000E180;
constexpr std::uint32_t k_nvic_ipr = 0xE000E400;

constexpr std::uint8_t k_irq_usart1 = 37;
constexpr std::uint8_t k_irq_usart2 = 38;
constexpr std::uint8_t k_irq_usart3 = 39;
constexpr std::uint8_t k_irq_uart4 = 52;
constexpr std::uint8_t k_irq_uart5 = 53;
constexpr std::uint8_t k_irq_usart6 = 71;

constexpr std::uint8_t k_rx_buf_size = 64;
constexpr std::uint8_t k_rx_buf_mask = k_rx_buf_size - 1;

struct uart_rx_state
{
    volatile char buf[k_rx_buf_size];
    volatile std::uint8_t head;
    volatile std::uint8_t tail;
    ::hephaestus::hal::uart_rx_notify_fn notify_fn;
    void* notify_arg;
    bool enabled;
};

uart_rx_state s_rx_state[7];

std::uint32_t uart_base(::hephaestus::hal::uart_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::uart_id::usart1: return k_usart1_base;
        case ::hephaestus::hal::uart_id::usart2: return k_usart2_base;
        case ::hephaestus::hal::uart_id::usart3: return k_usart3_base;
        case ::hephaestus::hal::uart_id::uart4: return k_uart4_base;
        case ::hephaestus::hal::uart_id::uart5: return k_uart5_base;
        case ::hephaestus::hal::uart_id::usart6: return k_usart6_base;
        default: break;
    }
    return k_usart1_base;
}

std::uint32_t uart_peripheral_clock(::hephaestus::hal::uart_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::uart_id::usart1:
        case ::hephaestus::hal::uart_id::usart6: return g_apb2_clock;
        default: return g_apb1_clock;
    }
}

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

std::uint8_t uart_irq_number(::hephaestus::hal::uart_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::uart_id::usart1: return k_irq_usart1;
        case ::hephaestus::hal::uart_id::usart2: return k_irq_usart2;
        case ::hephaestus::hal::uart_id::usart3: return k_irq_usart3;
        case ::hephaestus::hal::uart_id::uart4: return k_irq_uart4;
        case ::hephaestus::hal::uart_id::uart5: return k_irq_uart5;
        case ::hephaestus::hal::uart_id::usart6: return k_irq_usart6;
        default: break;
    }
    return k_irq_usart1;
}

void nvic_enable_irq(std::uint8_t irqn)
{
    reg(k_nvic_iser + (irqn / 32) * 4) = 1U << (irqn % 32);
}

void nvic_disable_irq(std::uint8_t irqn)
{
    reg(k_nvic_icer + (irqn / 32) * 4) = 1U << (irqn % 32);
}

void nvic_set_priority(std::uint8_t irqn, std::uint8_t priority)
{
    volatile std::uint8_t* ipr = reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr);
    ipr[irqn] = priority;
}

void handle_uart_rx_irq(::hephaestus::hal::uart_id id)
{
    std::uint32_t base = uart_base(id);
    std::uint32_t isr = reg(base + k_isr);
    std::uint8_t dr = static_cast<std::uint8_t>(reg(base + k_rdr) & 0xFFU);
    if ((isr & k_isr_ore) != 0)
    {
        reg(base + k_icr) = k_isr_ore;
    }
    if ((isr & k_isr_rxne) == 0)
    {
        return;
    }

    uart_rx_state& state = s_rx_state[static_cast<std::uint8_t>(id)];
    std::uint8_t next_head = (state.head + 1) & k_rx_buf_mask;
    if (next_head != state.tail)
    {
        state.buf[state.head] = static_cast<char>(dr);
        state.head = next_head;
    }
    if (state.notify_fn != nullptr)
    {
        state.notify_fn(state.notify_arg);
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── transmit ─────────────────────────────────────────────────
void uart_init(const uart_config& config)
{
    // Cadence-only; STM32 has no CHMODE local loopback.
    [[maybe_unused]] const bool discarded_0 = config.local_loopback;

    std::uint32_t base = uart_base(config.id);
    std::uint32_t pclk = uart_peripheral_clock(config.id);

    reg(base + k_cr1) &= ~k_cr1_ue;
    reg(base + k_cr1) = k_cr1_te | k_cr1_re;
    reg(base + k_cr2) = 0;
    reg(base + k_cr3) = 0;
    if (config.baud_rate != 0)
    {
        reg(base + k_brr) = pclk / config.baud_rate;
    }
    reg(base + k_cr1) |= k_cr1_ue;
}

void uart_put_char(uart_id id, char c)
{
    std::uint32_t base = uart_base(id);
    while ((reg(base + k_isr) & k_isr_txe) == 0)
    {
    }
    reg(base + k_tdr) = static_cast<std::uint32_t>(c);
}

void uart_write(uart_id id, const char* data, std::size_t length)
{
    std::uint32_t saved = disable_irq();
    for (std::size_t i = 0; i < length; ++i)
    {
        uart_put_char(id, data[i]);
    }
    restore_irq(saved);
}

void uart_write_string(uart_id id, const char* str)
{
    uart_write(id, str, std::strlen(str));
}

// ── receive ──────────────────────────────────────────────────
char uart_get_char(uart_id id)
{
    uart_rx_state& state = s_rx_state[static_cast<std::uint8_t>(id)];
    if (state.enabled)
    {
        while (state.head == state.tail)
        {
        }
        char c = static_cast<char>(state.buf[state.tail]);
        state.tail = (state.tail + 1) & k_rx_buf_mask;
        return c;
    }

    std::uint32_t base = uart_base(id);
    while ((reg(base + k_isr) & k_isr_rxne) == 0)
    {
    }
    return static_cast<char>(reg(base + k_rdr) & 0xFFU);
}

bool uart_try_get_char(uart_id id, char* c)
{
    uart_rx_state& state = s_rx_state[static_cast<std::uint8_t>(id)];
    if (state.enabled)
    {
        if (state.head == state.tail)
        {
            return false;
        }
        *c = static_cast<char>(state.buf[state.tail]);
        state.tail = (state.tail + 1) & k_rx_buf_mask;
        return true;
    }

    std::uint32_t base = uart_base(id);
    if ((reg(base + k_isr) & k_isr_rxne) == 0)
    {
        return false;
    }
    *c = static_cast<char>(reg(base + k_rdr) & 0xFFU);
    return true;
}

// ── interrupt ────────────────────────────────────────────────
void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg)
{
    std::uint32_t saved = disable_irq();
    uart_rx_state& state = s_rx_state[static_cast<std::uint8_t>(id)];
    state.head = 0;
    state.tail = 0;
    state.notify_fn = notify_fn;
    state.notify_arg = arg;
    state.enabled = true;

    std::uint8_t irqn = uart_irq_number(id);
    nvic_set_priority(irqn, 0x80);
    std::uint32_t base = uart_base(id);
    reg(base + k_cr1) |= k_cr1_rxneie;
    nvic_enable_irq(irqn);
    restore_irq(saved);
}

void uart_rx_interrupt_disable(uart_id id)
{
    std::uint32_t saved = disable_irq();
    std::uint32_t base = uart_base(id);
    reg(base + k_cr1) &= ~k_cr1_rxneie;
    nvic_disable_irq(uart_irq_number(id));
    s_rx_state[static_cast<std::uint8_t>(id)].enabled = false;
    restore_irq(saved);
}

std::uint8_t uart_rx_buffer_count(uart_id id)
{
    uart_rx_state& state = s_rx_state[static_cast<std::uint8_t>(id)];
    return (state.head - state.tail) & k_rx_buf_mask;
}
} // namespace hal
} // namespace hephaestus

extern "C" void usart1_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::usart1);
}

extern "C" void usart2_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::usart2);
}

extern "C" void usart3_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::usart3);
}

extern "C" void uart4_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::uart4);
}

extern "C" void uart5_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::uart5);
}

extern "C" void usart6_irq_handler()
{
    handle_uart_rx_irq(::hephaestus::hal::uart_id::usart6);
}
