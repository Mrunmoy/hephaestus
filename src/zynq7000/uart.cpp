// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS UART driver (Cadence UART IP)
//
// Implements the ::hephaestus::hal::uart* interface for Zynq PS UART0/UART1.
// UART0 base: 0xE0000000, UART1 base: 0xE0001000.
//
// Baud rate: baud = uart_ref_clk / (CD * (BDIV + 1))
// where CD is BRGR register value and BDIV is baud rate divider.

#include "hephaestus/hal/uart.hpp"

#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "uart_tx_ring.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
// PS UART base addresses
constexpr std::uint32_t k_uart0_base = 0xE0000000;
constexpr std::uint32_t k_uart1_base = 0xE0001000;

// GIC SPI IDs (UG585)
constexpr std::uint32_t k_uart0_gic_id = 59u;
constexpr std::uint32_t k_uart1_gic_id = 82u;

// Register offsets
constexpr std::uint32_t k_cr = 0x00;    // Control register
constexpr std::uint32_t k_mr = 0x04;    // Mode register
constexpr std::uint32_t k_ier = 0x08;   // Interrupt enable
constexpr std::uint32_t k_idr = 0x0C;   // Interrupt disable
constexpr std::uint32_t k_isr = 0x14;   // Interrupt status (W1C)
constexpr std::uint32_t k_brgr = 0x18;  // Baud rate generator (CD)
constexpr std::uint32_t k_rx_wm = 0x20; // RX watermark
constexpr std::uint32_t k_sr = 0x2C;    // Channel status
constexpr std::uint32_t k_fifo = 0x30;  // TX/RX data FIFO
constexpr std::uint32_t k_bdiv = 0x34;  // Baud rate divider

// UG585 UART Chnl_int_sts_reg0. RTRIG is bit 0 and TOUT is bit 8
// (the RX path already uses those). TEMPTY is bit 3, same place as
// Channel_sts_reg0 TEMPTY (k_sr_tx_empty).
constexpr std::uint32_t k_isr_rx_trig = 1u << 0;
constexpr std::uint32_t k_isr_tx_empty = 1u << 3;
constexpr std::uint32_t k_isr_timeout = 1u << 8;

// CR bits (per Zynq TRM, UART Control Register, Table 19-1)
constexpr std::uint32_t k_cr_rx_res = 1U << 0; // RX logic reset
constexpr std::uint32_t k_cr_tx_res = 1U << 1; // TX logic reset
constexpr std::uint32_t k_cr_rx_en = 1U << 2;  // RX enable
constexpr std::uint32_t k_cr_rx_dis = 1U << 3; // RX disable
constexpr std::uint32_t k_cr_tx_en = 1U << 4;  // TX enable
constexpr std::uint32_t k_cr_tx_dis = 1U << 5; // TX disable

// MR bits for 8N1
// Bits 1:0 = CLKS (0 = uart_ref_clk)
// Bits 2:1 = CHRL (0x = 8 bit)
// Bits 5:3 = PAR  (100 = no parity)
// Bits 7:6 = NBSTOP (00 = 1 stop bit)
// Bits 9:8 = CHMODE (00 = normal, 10 = local loopback)
constexpr std::uint32_t k_mr8n1 = (0x4U << 3); // PAR=100 (no parity), rest 0
constexpr std::uint32_t k_mr_chmode_shift = 8u;
constexpr std::uint32_t k_mr_chmode_local_loop = 0x2u;

// SR bits
constexpr std::uint32_t k_sr_rx_empty = 1U << 1; // RX FIFO empty
constexpr std::uint32_t k_sr_tx_full = 1U << 4;  // TX FIFO full
constexpr std::uint32_t k_sr_tx_empty = 1U << 3; // TX FIFO empty

// Default baud rate divider (BDIV + 1 divides the CD output)
constexpr std::uint32_t k_default_bdiv = 4; // BDIV register value

constexpr std::uint8_t k_rx_buf_size = 64;
constexpr std::uint8_t k_rx_buf_mask = k_rx_buf_size - 1;

struct rx_state
{
    volatile std::uint8_t head;
    volatile std::uint8_t tail;
    volatile bool enabled;
    ::hephaestus::hal::uart_rx_notify_fn notify_fn;
    void* notify_arg;
    std::uint8_t buf[k_rx_buf_size];
};

rx_state s_rx_state[2]{};
::hephaestus::hal::uart_tx_ring s_tx_ring[2]{};
bool s_tx_gic_armed[2]{};

bool irqs_already_off()
{
    std::uint32_t cpsr;
    __asm volatile("mrs %0, cpsr" : "=r"(cpsr));
    return (cpsr & 0x80u) != 0u;
}

std::uint32_t uart_instance(::hephaestus::hal::uart_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::uart_id::uart0:
        case ::hephaestus::hal::uart_id::usart1: // Map STM32 "primary serial" to Zynq UART0
            return 0u;
        default: return 1u; // secondary → UART1
    }
}

std::uint32_t uart_base(::hephaestus::hal::uart_id id)
{
    return (uart_instance(id) == 0u) ? k_uart0_base : k_uart1_base;
}

std::uint32_t uart_gic_id(::hephaestus::hal::uart_id id)
{
    return (uart_instance(id) == 0u) ? k_uart0_gic_id : k_uart1_gic_id;
}

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint32_t disable_irq()
{
    return ::hephaestus::hal::irq_adapter_disable();
}

void restore_irq(std::uint32_t cookie)
{
    ::hephaestus::hal::irq_adapter_restore(cookie);
}

// Fill the hardware FIFO from the ring. Caller has IRQs masked.
// UG585: Intrpt_en / Intrpt_dis take a 1 in each bit to set or clear.
void pump_tx(std::uint32_t inst)
{
    const std::uint32_t base = (inst == 0u) ? k_uart0_base : k_uart1_base;
    ::hephaestus::hal::uart_tx_ring& tx = s_tx_ring[inst];
    std::uint8_t byte = 0;
    while (!tx.empty() && (reg(base + k_sr) & k_sr_tx_full) == 0u)
    {
        if (!tx.pop(&byte))
        {
            break;
        }
        reg(base + k_fifo) = byte;
    }

    if (!tx.empty())
    {
        reg(base + k_ier) = k_isr_tx_empty;
        if (!s_tx_gic_armed[inst])
        {
            const std::uint32_t gic_id = (inst == 0u) ? k_uart0_gic_id : k_uart1_gic_id;
            ::hephaestus::hal::irq_adapter_line_enable(gic_id, 0xA0u);
            s_tx_gic_armed[inst] = true;
        }
    }
    else
    {
        reg(base + k_idr) = k_isr_tx_empty;
    }
}

void enqueue_tx(::hephaestus::hal::uart_id id, const char* data, std::size_t length)
{
    if (data == nullptr || length == 0u)
    {
        return;
    }
    const bool caller_masked = irqs_already_off();
    const std::uint32_t inst = uart_instance(id);
    const std::uint32_t base = uart_base(id);
    std::size_t off = 0;
    while (off < length)
    {
        const std::uint32_t saved = disable_irq();
        while (off < length && s_tx_ring[inst].push(static_cast<std::uint8_t>(data[off])))
        {
            ++off;
        }
        pump_tx(inst);
        const bool waiting = off < length;
        restore_irq(saved);

        if (!waiting)
        {
            break;
        }
        if (caller_masked)
        {
            while ((reg(base + k_sr) & k_sr_tx_full) != 0u)
            {
            }
            continue;
        }
        // Prefer IRQ drain, but poll the FIFO if the ring stays full (GIC TX-empty
        // missed / masked). Otherwise gem-probe-sized bursts deadlock forever in
        // full() with the DHCP wait never progressing.
        while (s_tx_ring[inst].full())
        {
            const std::uint32_t nested = disable_irq();
            pump_tx(inst);
            restore_irq(nested);
            if (s_tx_ring[inst].full() && (reg(base + k_sr) & k_sr_tx_full) != 0u)
            {
                while ((reg(base + k_sr) & k_sr_tx_full) != 0u)
                {
                }
            }
        }
    }

    // Finish any bytes left in the ring (IRQ-only drain can stall on bare-metal
    // images if TEMPTY is delayed). Same poll pattern as the full-ring path.
    while (!s_tx_ring[inst].empty())
    {
        const std::uint32_t nested = disable_irq();
        pump_tx(inst);
        restore_irq(nested);
        if (!s_tx_ring[inst].empty() && (reg(base + k_sr) & k_sr_tx_full) != 0u)
        {
            while ((reg(base + k_sr) & k_sr_tx_full) != 0u)
            {
            }
        }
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
    std::uint32_t base = uart_base(config.id);

    // Disable TX and RX
    reg(base + k_cr) = k_cr_tx_dis | k_cr_rx_dis;

    // Reset TX and RX logic
    reg(base + k_cr) = k_cr_tx_res | k_cr_rx_res;

    // Configure baud rate
    // baud = uart_ref_clk / (CD * (BDIV + 1))
    // CD = uart_ref_clk / (baud * (BDIV + 1))
    std::uint32_t ref_clk = g_apb1_clock; // UART reference clock
    std::uint32_t bdiv = k_default_bdiv;
    std::uint32_t cd = ref_clk / (config.baud_rate * (bdiv + 1));
    if (cd < 1)
    {
        cd = 1;
    }

    reg(base + k_bdiv) = bdiv;
    reg(base + k_brgr) = cd;

    // Configure mode: 8N1, optional local loopback (CHMODE), uart_ref_clk
    std::uint32_t mr = k_mr8n1;
    if (config.local_loopback)
    {
        mr |= (k_mr_chmode_local_loop << k_mr_chmode_shift);
    }
    reg(base + k_mr) = mr;

    // Enable TX and RX
    reg(base + k_cr) = k_cr_tx_en | k_cr_rx_en;
}

void uart_put_char(uart_id id, char c)
{
    enqueue_tx(id, &c, 1u);
}

void uart_write(uart_id id, const char* data, std::size_t length)
{
    enqueue_tx(id, data, length);
}

void uart_write_string(uart_id id, const char* str)
{
    uart_write(id, str, std::strlen(str));
}

// ── receive ──────────────────────────────────────────────────
char uart_get_char(uart_id id)
{
    rx_state& state = s_rx_state[uart_instance(id)];
    if (state.enabled)
    {
        while (state.head == state.tail)
        {
        }
        char c = static_cast<char>(state.buf[state.tail]);
        state.tail = static_cast<std::uint8_t>((state.tail + 1) & k_rx_buf_mask);
        return c;
    }

    std::uint32_t base = uart_base(id);
    while ((reg(base + k_sr) & k_sr_rx_empty) != 0)
    {
    }
    return static_cast<char>(reg(base + k_fifo) & 0xFFU);
}

bool uart_try_get_char(uart_id id, char* c)
{
    rx_state& state = s_rx_state[uart_instance(id)];
    if (state.enabled)
    {
        if (state.head == state.tail)
        {
            return false;
        }
        *c = static_cast<char>(state.buf[state.tail]);
        state.tail = static_cast<std::uint8_t>((state.tail + 1) & k_rx_buf_mask);
        return true;
    }

    std::uint32_t base = uart_base(id);
    if ((reg(base + k_sr) & k_sr_rx_empty) != 0)
    {
        return false;
    }
    *c = static_cast<char>(reg(base + k_fifo) & 0xFFU);
    return true;
}

// ── interrupt ────────────────────────────────────────────────
void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg)
{
    std::uint32_t saved = disable_irq();
    rx_state& state = s_rx_state[uart_instance(id)];
    state.head = 0;
    state.tail = 0;
    state.notify_fn = notify_fn;
    state.notify_arg = arg;
    state.enabled = true;

    const std::uint32_t base = uart_base(id);
    // Drain any stale RX before arming.
    while ((reg(base + k_sr) & k_sr_rx_empty) == 0)
    {
        [[maybe_unused]] volatile std::uint32_t discard = reg(base + k_fifo);
    }
    reg(base + k_rx_wm) = 1u;
    reg(base + k_isr) = k_isr_rx_trig | k_isr_timeout;
    reg(base + k_ier) = k_isr_rx_trig | k_isr_timeout;

    ::hephaestus::hal::irq_adapter_line_enable(uart_gic_id(id), 0xA0u);
    restore_irq(saved);
}

void uart_rx_interrupt_disable(uart_id id)
{
    std::uint32_t saved = disable_irq();
    const std::uint32_t base = uart_base(id);
    reg(base + k_idr) = k_isr_rx_trig | k_isr_timeout;
    const std::uint32_t inst = uart_instance(id);
    s_rx_state[inst].enabled = false;
    if (s_tx_ring[inst].empty())
    {
        ::hephaestus::hal::irq_adapter_line_disable(uart_gic_id(id));
        s_tx_gic_armed[inst] = false;
    }
    restore_irq(saved);
}

std::uint8_t uart_rx_buffer_count(uart_id id)
{
    rx_state& state = s_rx_state[uart_instance(id)];
    return static_cast<std::uint8_t>((state.head - state.tail) & k_rx_buf_mask);
}

bool uart_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    std::uint32_t inst = 0;
    std::uint32_t base = k_uart0_base;
    if (gic_id == k_uart1_gic_id)
    {
        inst = 1;
        base = k_uart1_base;
    }
    else if (gic_id != k_uart0_gic_id)
    {
        return false;
    }

    const std::uint32_t isr = reg(base + k_isr);
    std::uint32_t clear = 0;
    if ((isr & k_isr_tx_empty) != 0u)
    {
        pump_tx(inst);
        clear |= k_isr_tx_empty;
    }

    rx_state& state = s_rx_state[inst];
    if (!state.enabled && clear == 0u)
    {
        // TX-armed console: still claim the SPI so irq_stubs does not mask it.
        if (s_tx_gic_armed[inst])
        {
            pump_tx(inst);
            reg(base + k_isr) = k_isr_tx_empty;
            return true;
        }
        return false;
    }
    if (!state.enabled)
    {
        reg(base + k_isr) = clear;
        return true;
    }

    reg(base + k_isr) = isr;
    clear = 0;

    bool got = false;
    while ((reg(base + k_sr) & k_sr_rx_empty) == 0)
    {
        const std::uint8_t byte = static_cast<std::uint8_t>(reg(base + k_fifo) & 0xFFU);
        const std::uint8_t next = static_cast<std::uint8_t>((state.head + 1) & k_rx_buf_mask);
        if (next != state.tail)
        {
            state.buf[state.head] = byte;
            state.head = next;
            got = true;
        }
    }

    if (got && state.notify_fn != nullptr)
    {
        state.notify_fn(state.notify_arg);
    }
    return true;
}
} // namespace hal
} // namespace hephaestus
