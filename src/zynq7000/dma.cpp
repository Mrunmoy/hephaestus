// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PL330 DMAC — M2M with DMASEV + GIC done IRQ (channel 0).
// Register map: ARM DDI0424. Debug DMAGO encoding per TRM §3.3.7.

#include "hephaestus/hal/dma.hpp"

#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_dmac_base = 0xF8003000u;
constexpr std::uint32_t k_dmac_cfg = k_dmac_base + 0x030u; // DMA configuration
constexpr std::uint32_t k_dmac_int_en = k_dmac_base + 0x020u;
constexpr std::uint32_t k_dmac_int_event_clr = k_dmac_base + 0x02Cu;
constexpr std::uint32_t k_dmac_int_status = k_dmac_base + 0x028u;
constexpr std::uint32_t k_cs0 = k_dmac_base + 0x100u;
[[maybe_unused]] constexpr std::uint32_t k_cpc0 = k_dmac_base + 0x104u;
constexpr std::uint32_t k_ftr0 = k_dmac_base + 0x040u;
constexpr std::uint32_t k_dbg_status = k_dmac_base + 0xD00u;
constexpr std::uint32_t k_dbg_cmd = k_dmac_base + 0xD04u;
constexpr std::uint32_t k_dbg_inst0 = k_dmac_base + 0xD08u;
constexpr std::uint32_t k_dbg_inst1 = k_dmac_base + 0xD0Cu;

constexpr std::uint32_t k_dmac_abort_gic = 45u;
constexpr std::uint32_t k_dmac_event0_gic = 46u;

// CCR: src_inc=bit0, src_burst_size=bits[3:1] (000=1B), dst_inc=bit14,
// dst_burst_size=bits[17:15] (000=1B).
constexpr std::uint32_t k_ccr_m2m_byte = (1u << 0) | (1u << 14);

constexpr std::uint32_t k_cs_stopped = 0u;
[[maybe_unused]] constexpr std::uint32_t k_cs_executing = 1u;

alignas(64) std::uint8_t g_prog[128];
bool g_busy = false;
bool g_inited = false;
bool g_irq_on = false;
volatile bool g_irq_done = false;
volatile std::uint8_t g_irq_flags = 0;
::hephaestus::hal::dma_config g_cfg{};
::hephaestus::hal::dma_callback_fn g_cb = nullptr;
void* g_cb_arg = nullptr;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void emit_byte(std::uint8_t*& p, std::uint8_t b)
{
    *p++ = b;
}

void emit_mov(std::uint8_t*& p, std::uint8_t rd, std::uint32_t imm)
{
    emit_byte(p, 0xBCu);
    emit_byte(p, rd & 0x7u);
    emit_byte(p, static_cast<std::uint8_t>(imm));
    emit_byte(p, static_cast<std::uint8_t>(imm >> 8));
    emit_byte(p, static_cast<std::uint8_t>(imm >> 16));
    emit_byte(p, static_cast<std::uint8_t>(imm >> 24));
}

std::uint32_t build_program(std::uint32_t src, std::uint32_t dst, std::uint16_t count)
{
    std::uint8_t* p = g_prog;
    emit_mov(p, 0, src);            // SAR
    emit_mov(p, 2, dst);            // DAR
    emit_mov(p, 1, k_ccr_m2m_byte); // CCR

    // Cap loop at 256 iterations per DMALP lc0 (8-bit iter).
    std::uint16_t remaining = count;
    while (remaining > 0)
    {
        const std::uint16_t chunk = (remaining > 256u) ? 256u : remaining;
        emit_byte(p, 0x20u); // DMALP lc0
        emit_byte(p, static_cast<std::uint8_t>(chunk - 1u));
        std::uint8_t* loop_body = p;
        emit_byte(p, 0x04u); // DMALD
        emit_byte(p, 0x08u); // DMAST
        const std::uint8_t back = static_cast<std::uint8_t>(p - loop_body);
        emit_byte(p, 0x38u); // DMALPEND
        emit_byte(p, back);
        remaining = static_cast<std::uint16_t>(remaining - chunk);
    }

    // DMASEV event 0 — raises GIC SPI when INTEN bit0 is set.
    emit_byte(p, 0x34u);
    emit_byte(p, static_cast<std::uint8_t>(0u << 3));
    emit_byte(p, 0x00u); // DMAEND
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_prog));
}

void arm_dma_irq()
{
    g_irq_on = true;
    reg(k_dmac_int_en) = 0xFFu; // DMASEV → IRQ for events 0..7
    ::hephaestus::hal::irq_adapter_line_enable(k_dmac_event0_gic, 0xA0u);
    ::hephaestus::hal::irq_adapter_line_enable(k_dmac_abort_gic, 0xA0u);
}

void clean_dcache_range(std::uint32_t addr, std::uint32_t size)
{
    const std::uint32_t line = 32u;
    const std::uint32_t start = addr & ~(line - 1u);
    const std::uint32_t end = addr + size;
    for (std::uint32_t a = start; a < end; a += line)
    {
        __asm volatile("mcr p15, 0, %0, c7, c10, 1" ::"r"(a) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void invalidate_dcache_range(std::uint32_t addr, std::uint32_t size)
{
    const std::uint32_t line = 32u;
    const std::uint32_t start = addr & ~(line - 1u);
    const std::uint32_t end = addr + size;
    for (std::uint32_t a = start; a < end; a += line)
    {
        __asm volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(a) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void exec_debug(std::uint32_t inst0, std::uint32_t inst1)
{
    while ((reg(k_dbg_status) & 0x1u) != 0u)
    {
    }
    reg(k_dbg_inst0) = inst0;
    reg(k_dbg_inst1) = inst1;
    reg(k_dbg_cmd) = 0;
}

void dmago(std::uint32_t prog_pa, std::uint8_t channel)
{
    // DBGINST0[31:24]=channel, [23:16]=0xA0 (DMAGO), [15:0]=0
    // DBGINST1 = 32-bit program address
    const std::uint32_t inst0 = (static_cast<std::uint32_t>(channel) << 24) | (0xA0u << 16);
    exec_debug(inst0, prog_pa);
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── transfer ─────────────────────────────────────────────────
void dma_init(const dma_config& config)
{
    g_cfg = config;
    g_inited = (config.direction == dma_direction::memory_to_memory);
    g_busy = false;
    if (!g_inited)
    {
        return;
    }
    // DMACs are typically already clocked by FSBL; ensure manager thread on.
    reg(k_dmac_cfg) = 0x1u;
    arm_dma_irq();
}

void dma_start(dma_controller /* controller */, dma_stream /* stream */,
               std::uint32_t peripheral_addr, std::uint32_t memory_addr, std::uint16_t count,
               dma_callback_fn callback, void* arg)
{
    g_cb = callback;
    g_cb_arg = arg;

    if (!g_inited || count == 0 || g_busy)
    {
        if (callback != nullptr)
        {
            callback(arg, k_dma_flag_error);
        }
        return;
    }

    g_busy = true;
    const std::uint32_t prog_pa = build_program(peripheral_addr, memory_addr, count);
    clean_dcache_range(prog_pa, sizeof(g_prog));
    clean_dcache_range(peripheral_addr, count);
    invalidate_dcache_range(memory_addr, count);

    g_irq_done = false;
    g_irq_flags = 0;
    dmago(prog_pa, 0);

    // Prefer DMASEV IRQ; fall back to CS poll if IRQ never arrives.
    std::uint8_t flags = k_dma_flag_error;
    bool started = false;
    for (std::uint32_t i = 0; i < 1000000u; ++i)
    {
        if (g_irq_done)
        {
            flags = g_irq_flags;
            break;
        }
        const std::uint32_t cs = reg(k_cs0) & 0xFu;
        if (!started)
        {
            if (cs != k_cs_stopped)
            {
                started = true;
            }
        }
        else if (cs == k_cs_stopped)
        {
            flags = (reg(k_ftr0) == 0u) ? k_dma_flag_complete : k_dma_flag_error;
            break;
        }
        else if (cs >= 0xEu)
        {
            flags = k_dma_flag_error;
            break;
        }
    }

    invalidate_dcache_range(memory_addr, count);
    g_busy = false;
    if (g_cb != nullptr)
    {
        g_cb(g_cb_arg, flags);
    }
}

void dma_stop(dma_controller /* controller */, dma_stream /* stream */)
{
    g_busy = false;
}

bool dma_is_busy(dma_controller /* controller */, dma_stream /* stream */)
{
    return g_busy;
}

std::uint16_t dma_remaining(dma_controller /* controller */, dma_stream /* stream */)
{
    return 0;
}

// ── interrupt ────────────────────────────────────────────────
void dma_interrupt_enable(dma_controller /* controller */, dma_stream /* stream */)
{
    arm_dma_irq();
}
void dma_interrupt_disable(dma_controller /* controller */, dma_stream /* stream */)
{
    g_irq_on = false;
    reg(k_dmac_int_en) = 0u;
    ::hephaestus::hal::irq_adapter_line_disable(k_dmac_event0_gic);
    ::hephaestus::hal::irq_adapter_line_disable(k_dmac_abort_gic);
}
void dma_clear_flags(dma_controller /* controller */, std::uint8_t /* stream */) {}

// ── isr ──────────────────────────────────────────────────────
bool dma_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    if (!g_irq_on || (gic_id != k_dmac_event0_gic && gic_id != k_dmac_abort_gic))
    {
        return false;
    }
    const std::uint32_t st = reg(k_dmac_int_status);
    reg(k_dmac_int_event_clr) = st;
    if (gic_id == k_dmac_abort_gic || reg(k_ftr0) != 0u)
    {
        g_irq_flags = k_dma_flag_error;
    }
    else
    {
        g_irq_flags = k_dma_flag_complete;
    }
    g_irq_done = true;
    return true;
}
} // namespace hal
} // namespace hephaestus
