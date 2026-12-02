// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 DMA driver
//
// DMA1: 0x40026000, DMA2: 0x40026400
// Each controller has 8 streams, each stream has 6 registers at 0x18 stride.
// Stream registers start at base + 0x10.
//
// Interrupt status: LISR (streams 0-3), HISR (streams 4-7)
// Clear flags: LIFCR, HIFCR

#include "hephaestus/hal/dma.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_dma1_base = 0x40026000;
constexpr std::uint32_t k_dma2_base = 0x40026400;

// Global registers (offset from controller base)
constexpr std::uint32_t k_lisr = 0x00;
constexpr std::uint32_t k_hisr = 0x04;
constexpr std::uint32_t k_lifcr = 0x08;
constexpr std::uint32_t k_hifcr = 0x0C;

// Per-stream registers (offset from stream base)
constexpr std::uint32_t k_sx_cr = 0x00;
constexpr std::uint32_t k_sx_ndtr = 0x04;
constexpr std::uint32_t k_sx_par = 0x08;
constexpr std::uint32_t k_sx_m0ar = 0x0C;
constexpr std::uint32_t k_sx_fcr = 0x14;

// CR bit positions
constexpr std::uint32_t k_cr_en = 0;
constexpr std::uint32_t k_cr_htie = 3;
constexpr std::uint32_t k_cr_pfctrl = 5;
constexpr std::uint32_t k_cr_teie = 2;
constexpr std::uint32_t k_cr_tcie = 4;
constexpr std::uint32_t k_cr_dir = 6;
constexpr std::uint32_t k_cr_circ = 8;
constexpr std::uint32_t k_cr_pinc = 9;
constexpr std::uint32_t k_cr_minc = 10;
constexpr std::uint32_t k_cr_psize = 11;
constexpr std::uint32_t k_cr_msize = 13;
constexpr std::uint32_t k_cr_pl = 16;
constexpr std::uint32_t k_cr_chsel = 25;

// IRQ status bit offsets per stream within LISR/HISR
// Streams 0,4 -> bits 0-5;  1,5 -> bits 6-11;  2,6 -> bits 16-21;  3,7 -> bits 22-27
constexpr std::uint32_t k_stream_bit_offset[4] = {0, 6, 16, 22};

// Flag bits within each stream's status group
constexpr std::uint32_t k_htif = 4;
constexpr std::uint32_t k_tcif = 5;
constexpr std::uint32_t k_teif = 3;

// NVIC
constexpr std::uint32_t k_nvic_iser = 0xE000E100;
constexpr std::uint32_t k_nvic_icer = 0xE000E180;

// DMA1 stream0-7 IRQs 11-17,47; DMA2 stream0-7 IRQs 56-60,68-70
constexpr std::uint8_t k_dma1_irq[8] = {11, 12, 13, 14, 15, 16, 17, 47};
constexpr std::uint8_t k_dma2_irq[8] = {56, 57, 58, 59, 60, 68, 69, 70};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint32_t controller_base(::hephaestus::hal::dma_controller c)
{
    return (c == ::hephaestus::hal::dma_controller::dma1) ? k_dma1_base : k_dma2_base;
}

std::uint32_t stream_base(std::uint32_t base, ::hephaestus::hal::dma_stream s)
{
    return base + 0x10 + static_cast<std::uint32_t>(s) * 0x18;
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

struct dma_stream_state
{
    ::hephaestus::hal::dma_callback_fn callback = nullptr;
    void* arg = nullptr;
    bool half_transfer_interrupt = false;
};

dma_stream_state s_state[2][8];

void nvic_enable_irq(std::uint8_t irqn)
{
    reg(k_nvic_iser + (irqn / 32U) * 4U) = 1U << (irqn % 32U);
}

void nvic_disable_irq(std::uint8_t irqn)
{
    reg(k_nvic_icer + (irqn / 32U) * 4U) = 1U << (irqn % 32U);
}

std::uint8_t dma_irq_number(::hephaestus::hal::dma_controller c, ::hephaestus::hal::dma_stream s)
{
    const std::uint8_t idx = static_cast<std::uint8_t>(s);
    return (c == ::hephaestus::hal::dma_controller::dma1) ? k_dma1_irq[idx] : k_dma2_irq[idx];
}

void clear_stream_flags(std::uint32_t base, std::uint8_t stream_idx)
{
    std::uint32_t local_idx = stream_idx & 0x03;
    std::uint32_t shift = k_stream_bit_offset[local_idx];
    std::uint32_t mask = 0x3DU << shift; // All 6 flag bits

    if (stream_idx < 4)
    {
        reg(base + k_lifcr) = mask;
    }
    else
    {
        reg(base + k_hifcr) = mask;
    }
}

void handle_dma_irq(std::uint8_t controller_idx, std::uint8_t stream_idx)
{
    std::uint32_t base = (controller_idx == 0) ? k_dma1_base : k_dma2_base;
    std::uint32_t local_idx = stream_idx & 0x03;
    std::uint32_t shift = k_stream_bit_offset[local_idx];

    // Read status register
    std::uint32_t status;
    if (stream_idx < 4)
    {
        status = reg(base + k_lisr);
    }
    else
    {
        status = reg(base + k_hisr);
    }

    std::uint8_t flags = 0;
    if (status & (1U << (shift + k_htif)))
    {
        flags |= ::hephaestus::hal::k_dma_flag_half;
    }
    if (status & (1U << (shift + k_tcif)))
    {
        flags |= ::hephaestus::hal::k_dma_flag_complete;
    }
    if (status & (1U << (shift + k_teif)))
    {
        flags |= ::hephaestus::hal::k_dma_flag_error;
    }

    // Clear flags
    clear_stream_flags(base, stream_idx);

    // Invoke callback
    dma_stream_state& st = s_state[controller_idx][stream_idx];
    if (st.callback && flags)
    {
        st.callback(st.arg, flags);
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── transfer ─────────────────────────────────────────────────
void dma_init(const dma_config& config)
{
    std::uint32_t base = controller_base(config.controller);
    std::uint32_t sbase = stream_base(base, config.stream);
    std::uint8_t stream_idx = static_cast<std::uint8_t>(config.stream);

    // Disable stream first
    reg(sbase + k_sx_cr) &= ~(1U << k_cr_en);

    // Wait until EN bit clears
    while (reg(sbase + k_sx_cr) & (1U << k_cr_en))
    {
    }

    // Clear all interrupt flags for this stream
    clear_stream_flags(base, stream_idx);

    // Build CR value
    std::uint32_t cr = 0;
    cr |= (static_cast<std::uint32_t>(config.channel) << k_cr_chsel);
    cr |= (static_cast<std::uint32_t>(config.direction) << k_cr_dir);
    cr |= (static_cast<std::uint32_t>(config.peripheral_size) << k_cr_psize);
    cr |= (static_cast<std::uint32_t>(config.memory_size) << k_cr_msize);
    cr |= (static_cast<std::uint32_t>(config.priority) << k_cr_pl);

    if (config.peripheral_increment)
    {
        cr |= (1U << k_cr_pinc);
    }
    if (config.memory_increment)
    {
        cr |= (1U << k_cr_minc);
    }
    if (config.circular)
    {
        cr |= (1U << k_cr_circ);
    }
    if (config.peripheral_flow)
    {
        cr |= (1U << k_cr_pfctrl);
    }

    reg(sbase + k_sx_cr) = cr;

    // Disable direct mode (use FIFO with threshold = full)
    reg(sbase + k_sx_fcr) = 0x21; // DMDIS=1, FTH=01 (1/2 full)

    const std::uint8_t ctrl_idx = static_cast<std::uint8_t>(config.controller);
    s_state[ctrl_idx][stream_idx].half_transfer_interrupt = config.half_transfer_interrupt;
}

void dma_start(dma_controller controller, dma_stream stream, std::uint32_t peripheral_addr,
               std::uint32_t memory_addr, std::uint16_t count, dma_callback_fn callback, void* arg)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    std::uint8_t ctrl_idx = static_cast<std::uint8_t>(controller);
    std::uint8_t stream_idx = static_cast<std::uint8_t>(stream);

    std::uint32_t saved = disable_irq();

    // Store callback
    s_state[ctrl_idx][stream_idx].callback = callback;
    s_state[ctrl_idx][stream_idx].arg = arg;

    // Configure addresses and count
    reg(sbase + k_sx_par) = peripheral_addr;
    reg(sbase + k_sx_m0ar) = memory_addr;
    reg(sbase + k_sx_ndtr) = count;

    // Clear flags
    clear_stream_flags(base, stream_idx);

    // Enable transfer complete and error interrupts, then enable stream
    std::uint32_t cr = reg(sbase + k_sx_cr);
    cr |= (1U << k_cr_tcie) | (1U << k_cr_teie);
    if (s_state[ctrl_idx][stream_idx].half_transfer_interrupt)
    {
        cr |= (1U << k_cr_htie);
    }
    cr |= (1U << k_cr_en);
    reg(sbase + k_sx_cr) = cr;

    if (callback != nullptr)
    {
        nvic_enable_irq(dma_irq_number(controller, stream));
    }

    restore_irq(saved);
}

void dma_stop(dma_controller controller, dma_stream stream)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    std::uint8_t stream_idx = static_cast<std::uint8_t>(stream);

    // Disable stream
    reg(sbase + k_sx_cr) &= ~(1U << k_cr_en);

    // Wait until disabled
    while (reg(sbase + k_sx_cr) & (1U << k_cr_en))
    {
    }

    // Clear flags
    clear_stream_flags(base, stream_idx);
    nvic_disable_irq(dma_irq_number(controller, stream));
}

bool dma_is_busy(dma_controller controller, dma_stream stream)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    return (reg(sbase + k_sx_cr) & (1U << k_cr_en)) != 0;
}

std::uint16_t dma_remaining(dma_controller controller, dma_stream stream)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    return static_cast<std::uint16_t>(reg(sbase + k_sx_ndtr));
}

void dma_interrupt_enable(dma_controller controller, dma_stream stream)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    const std::uint8_t ctrl_idx = static_cast<std::uint8_t>(controller);
    const std::uint8_t stream_idx = static_cast<std::uint8_t>(stream);
    std::uint32_t saved = disable_irq();
    std::uint32_t cr = (1U << k_cr_tcie) | (1U << k_cr_teie);
    if (s_state[ctrl_idx][stream_idx].half_transfer_interrupt)
    {
        cr |= (1U << k_cr_htie);
    }
    reg(sbase + k_sx_cr) |= cr;
    nvic_enable_irq(dma_irq_number(controller, stream));
    restore_irq(saved);
}

void dma_interrupt_disable(dma_controller controller, dma_stream stream)
{
    std::uint32_t base = controller_base(controller);
    std::uint32_t sbase = stream_base(base, stream);
    std::uint32_t saved = disable_irq();
    reg(sbase + k_sx_cr) &= ~((1U << k_cr_tcie) | (1U << k_cr_teie) | (1U << k_cr_htie));
    nvic_disable_irq(dma_irq_number(controller, stream));
    restore_irq(saved);
}

void dma_clear_flags(dma_controller controller, std::uint8_t stream)
{
    if (stream >= 8U)
    {
        return;
    }

    std::uint32_t saved = disable_irq();
    clear_stream_flags(controller_base(controller), stream);
    restore_irq(saved);
}
} // namespace hal
} // namespace hephaestus

// ISR handlers -- DMA1 streams 0-7 (IRQs 11-17, 47)
extern "C" void dma1_stream0_irq_handler()
{
    handle_dma_irq(0, 0);
}
extern "C" void dma1_stream1_irq_handler()
{
    handle_dma_irq(0, 1);
}
extern "C" void dma1_stream2_irq_handler()
{
    handle_dma_irq(0, 2);
}
extern "C" void dma1_stream3_irq_handler()
{
    handle_dma_irq(0, 3);
}
extern "C" void dma1_stream4_irq_handler()
{
    handle_dma_irq(0, 4);
}
extern "C" void dma1_stream5_irq_handler()
{
    handle_dma_irq(0, 5);
}
extern "C" void dma1_stream6_irq_handler()
{
    handle_dma_irq(0, 6);
}
extern "C" void dma1_stream7_irq_handler()
{
    handle_dma_irq(0, 7);
}

// DMA2 streams 0-7 (IRQs 56-60, 68-70)
extern "C" void dma2_stream0_irq_handler()
{
    handle_dma_irq(1, 0);
}
extern "C" void dma2_stream1_irq_handler()
{
    handle_dma_irq(1, 1);
}
extern "C" void dma2_stream2_irq_handler()
{
    handle_dma_irq(1, 2);
}
extern "C" void dma2_stream3_irq_handler()
{
    handle_dma_irq(1, 3);
}
extern "C" void dma2_stream4_irq_handler()
{
    handle_dma_irq(1, 4);
}
extern "C" void dma2_stream5_irq_handler()
{
    handle_dma_irq(1, 5);
}
extern "C" void dma2_stream6_irq_handler()
{
    handle_dma_irq(1, 6);
}
extern "C" void dma2_stream7_irq_handler()
{
    handle_dma_irq(1, 7);
}
