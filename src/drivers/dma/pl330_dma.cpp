// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── Zynq-7000 PL330 DMAC registers (UG585 Ch. 9 / App. B.16 / ARM DDI0424)
constexpr std::uint32_t k_int_en = 0x020U;
constexpr std::uint32_t k_int_event_ris = 0x024U;
constexpr std::uint32_t k_int_status = 0x028U;
constexpr std::uint32_t k_int_clr = 0x02CU;
constexpr std::uint32_t k_dmac_cfg = 0x030U;
constexpr std::uint32_t k_ftr0 = 0x040U;
constexpr std::uint32_t k_cs0 = 0x100U;
// CPC0 is not a completion signal. A stale program counter while CS reads Stopped
// is rejected by the channel state, so this offset stays in the map unused.
[[maybe_unused]] constexpr std::uint32_t k_cpc0 = 0x104U;
constexpr std::uint32_t k_dbg_status = 0xD00U;
constexpr std::uint32_t k_dbg_cmd = 0xD04U;
constexpr std::uint32_t k_dbg_inst0 = 0xD08U;
constexpr std::uint32_t k_dbg_inst1 = 0xD0CU;

// CCR: src_inc=bit0, dst_inc=bit14 (1-byte single beat, incrementing addresses).
constexpr std::uint32_t k_ccr_m2m_byte = (1U << 0U) | (1U << 14U);

// PL330 instruction opcodes (ARM DDI0424 §4.3).
constexpr std::uint8_t k_op_dmaend = 0x00U;
constexpr std::uint8_t k_op_dmakill = 0x01U;
constexpr std::uint8_t k_op_dmald = 0x04U;
constexpr std::uint8_t k_op_dmast = 0x08U;
constexpr std::uint8_t k_op_dmawmb = 0x13U;
constexpr std::uint8_t k_op_dmalp_lc0 = 0x20U;
constexpr std::uint8_t k_op_dmalp_lc1 = 0x22U;
constexpr std::uint8_t k_op_dmasev = 0x34U;
constexpr std::uint8_t k_op_dmalpend_lc0 = 0x38U;
constexpr std::uint8_t k_op_dmalpend_lc1 = 0x3CU;
constexpr std::uint8_t k_op_dmamov = 0xBCU;
constexpr std::uint8_t k_op_dmago = 0xA0U;

constexpr std::uint32_t k_cs_stopped = 0U;
constexpr std::uint32_t k_cs_faulting = 0xEU;
constexpr std::uint8_t k_gic_priority = 0xA0U;

} // namespace

const pl330_dma_descriptor k_zynq7000_pl330_desc{0xF8003000U, 45U, 46U};

pl330_dma::pl330_dma(const pl330_dma_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t pl330_dma::init(const hal::dma_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    if (config.direction != hal::dma_direction::memory_to_memory)
    {
        return hal::error::k_no_sys;
    }

    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(0U, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(0U, m_owner_id, m_env->domain);
            if (acq != hal::error::k_ok)
            {
                return acq;
            }
            acquired_now = true;
        }
    }

    const std::int32_t clk_rc =
        m_env->clocks->enable_peripheral(clock_token_dma(config.controller));
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(0U, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    m_cfg = config;
    m_busy = false;
    m_last_ftr = 0U;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(m_desc->base, k_dmac_cfg, 0x1U);
    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(0U, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_io;
    }

    m_initialized = true;
    enable_interrupts();
    return hal::error::k_ok;
}

std::int32_t pl330_dma::deinit() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    if (m_ownership != nullptr && m_ownership->verify_owner(0U, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    const std::int32_t stop_rc = stop();
    if (stop_rc != hal::error::k_ok)
    {
        m_busy = true;
        m_buffer_unsafe = true;
        return hal::error::device_retains_buffer(stop_rc) ? stop_rc : hal::error::k_device_owned;
    }
    disable_interrupts();
    m_initialized = false;
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(0U, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return hal::error::k_ok;
}

std::int32_t pl330_dma::build_program(std::uint32_t src, std::uint32_t dst,
                                      std::uint16_t count) noexcept
{
    if (count == 0U)
    {
        return hal::error::k_invalid;
    }

    std::size_t pos = 0U;
    const auto emit = [&](std::uint8_t b) noexcept -> bool
    {
        if (pos >= k_program_capacity)
        {
            return false;
        }
        m_prog[pos++] = b;
        return true;
    };
    const auto emit_mov = [&](std::uint8_t rd, std::uint32_t imm) noexcept -> bool
    {
        return emit(k_op_dmamov) && emit(rd & 0x7U) && emit(static_cast<std::uint8_t>(imm)) &&
               emit(static_cast<std::uint8_t>(imm >> 8U)) &&
               emit(static_cast<std::uint8_t>(imm >> 16U)) &&
               emit(static_cast<std::uint8_t>(imm >> 24U));
    };

    if (!emit_mov(0U, src) || !emit_mov(2U, dst) || !emit_mov(1U, k_ccr_m2m_byte))
    {
        return hal::error::k_no_mem;
    }

    const std::uint16_t blocks = static_cast<std::uint16_t>(count / 256U);
    const std::uint16_t tail = static_cast<std::uint16_t>(count % 256U);

    // Encode blocks * 256 via nested DMALP lc0 + DMALP lc1 (max 256 * 256 = 65536).
    if (blocks > 0U)
    {
        if (!emit(k_op_dmalp_lc0) || !emit(static_cast<std::uint8_t>(blocks - 1U)))
        {
            return hal::error::k_no_mem;
        }
        const std::size_t outer_start = pos;
        if (!emit(k_op_dmalp_lc1) || !emit(255U))
        {
            return hal::error::k_no_mem;
        }
        const std::size_t inner_start = pos;
        if (!emit(k_op_dmald) || !emit(k_op_dmast))
        {
            return hal::error::k_no_mem;
        }
        const std::uint8_t inner_back = static_cast<std::uint8_t>(pos - inner_start);
        if (!emit(k_op_dmalpend_lc1) || !emit(inner_back))
        {
            return hal::error::k_no_mem;
        }
        const std::uint8_t outer_back = static_cast<std::uint8_t>(pos - outer_start);
        if (!emit(k_op_dmalpend_lc0) || !emit(outer_back))
        {
            return hal::error::k_no_mem;
        }
    }

    if (tail > 0U)
    {
        if (!emit(k_op_dmalp_lc0) || !emit(static_cast<std::uint8_t>(tail - 1U)))
        {
            return hal::error::k_no_mem;
        }
        const std::size_t tail_start = pos;
        if (!emit(k_op_dmald) || !emit(k_op_dmast))
        {
            return hal::error::k_no_mem;
        }
        const std::uint8_t tail_back = static_cast<std::uint8_t>(pos - tail_start);
        if (!emit(k_op_dmalpend_lc0) || !emit(tail_back))
        {
            return hal::error::k_no_mem;
        }
    }

    // DMAWMB drains outstanding stores before DMASEV. The event is not proof
    // that the last AXI beat has reached memory.
    if (!emit(k_op_dmawmb) || !emit(k_op_dmasev) || !emit(0U) || !emit(k_op_dmaend))
    {
        return hal::error::k_no_mem;
    }

    m_prog_len = pos;
    return hal::error::k_ok;
}

std::int32_t pl330_dma::exec_debug(std::uint32_t inst0, std::uint32_t inst1) noexcept
{
    const std::int32_t wait_rc = core::wait_register_bits(
        *m_env->bus, m_desc->base, k_dbg_status, 0x1U, 0U, *m_env->clock, 100000U, 200000U);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }
    m_env->bus->write32(m_desc->base, k_dbg_inst0, inst0);
    m_env->bus->write32(m_desc->base, k_dbg_inst1, inst1);
    m_env->bus->write32(m_desc->base, k_dbg_cmd, 0U);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void pl330_dma::finish_transfer(std::uint8_t flags) noexcept
{
    if (!m_busy)
    {
        return;
    }
    if (m_dst_addr != 0U && m_active_count > 0U)
    {
        m_env->cache->invalidate_from_device(m_dst_addr, m_active_count);
    }
    m_busy = false;
    const hal::dma_callback_fn cb = m_cb;
    void* const arg = m_cb_arg;
    m_cb = nullptr;
    m_cb_arg = nullptr;
    if (cb != nullptr)
    {
        cb(arg, flags);
    }
}

std::int32_t pl330_dma::start_async(std::uintptr_t src_addr, std::uintptr_t dst_addr,
                                    std::uint16_t count, hal::dma_callback_fn callback,
                                    void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !m_initialized ||
        count == 0U || src_addr == 0U || dst_addr == 0U)
    {
        if (callback != nullptr)
        {
            callback(arg, hal::k_dma_flag_error);
        }
        return hal::error::k_invalid;
    }

    if (m_ownership != nullptr && m_ownership->verify_owner(0U, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    if (m_buffer_unsafe)
    {
        return hal::error::k_device_owned;
    }
    if (m_busy)
    {
        return hal::error::k_busy;
    }
    const std::size_t line = m_env->cache->maintenance_line_bytes();
    if (!range_owns_cache_lines(src_addr, count, line) ||
        !range_owns_cache_lines(dst_addr, count, line))
    {
        return hal::error::k_invalid;
    }

    const std::int32_t prog_rc = build_program(static_cast<std::uint32_t>(src_addr),
                                               static_cast<std::uint32_t>(dst_addr), count);
    if (prog_rc != hal::error::k_ok)
    {
        return prog_rc;
    }

    const auto prog_pa = reinterpret_cast<std::uintptr_t>(m_prog.data());
    m_env->cache->clean_for_device(prog_pa, k_program_capacity);
    m_env->cache->clean_for_device(src_addr, count);
    m_env->cache->invalidate_from_device(dst_addr, count);
    m_env->cache->data_sync_barrier();

    m_prog_pa = static_cast<std::uint32_t>(prog_pa);
    m_cb = callback;
    m_cb_arg = arg;
    m_dst_addr = dst_addr;
    m_active_count = count;
    m_last_ftr = 0U;
    m_irq_done = false;
    m_irq_flags = 0U;
    m_busy = true;
    m_env->bus->write32(m_desc->base, k_int_clr, 1U);

    // DBGINST0[31:24]=channel 0, [23:16]=0xA0 (DMAGO), [15:0]=0. DBGINST1=program PA.
    const std::uint32_t inst0 = static_cast<std::uint32_t>(k_op_dmago) << 16U;
    const std::int32_t dbg_rc = exec_debug(inst0, m_prog_pa);
    if (dbg_rc != hal::error::k_ok)
    {
        if (stop() != hal::error::k_ok)
        {
            m_busy = true;
            m_buffer_unsafe = true;
            return hal::error::k_device_owned;
        }
        return dbg_rc;
    }
    return hal::error::k_ok;
}

std::int32_t pl330_dma::wait_for_completion(std::uint64_t timeout_us,
                                            std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }

    if (!m_busy && m_irq_done)
    {
        return (m_irq_flags == hal::k_dma_flag_complete) ? hal::error::k_ok : hal::error::k_io;
    }

    std::uint8_t flags = hal::k_dma_flag_error;
    bool resolved = false;
    bool started = false;
    const std::uint64_t start = m_env->clock->now_us();

    for (std::uint32_t i = 0U; i < max_polls; ++i)
    {
        if (m_irq_done)
        {
            flags = m_irq_flags;
            resolved = true;
            break;
        }
        const std::uint32_t cs = m_env->bus->read32(m_desc->base, k_cs0) & 0xFU;
        const std::uint32_t int_ris = m_env->bus->read32(m_desc->base, k_int_event_ris);
        if (m_env->bus->had_bus_fault())
        {
            if (stop() != hal::error::k_ok)
            {
                m_busy = true;
                m_buffer_unsafe = true;
                return hal::error::k_device_owned;
            }
            m_busy = true;
            finish_transfer(hal::k_dma_flag_error);
            return hal::error::k_io;
        }
        // A CPC still inside the reused microcode buffer is the previous run.
        // Completion while Stopped is the DMASEV interrupt, which start_async clears.
        const bool completed_via_ris = (int_ris & 1U) != 0U;

        if (!started)
        {
            if (cs != k_cs_stopped)
            {
                started = true;
            }
            else if (completed_via_ris)
            {
                m_last_ftr = m_env->bus->read32(m_desc->base, k_ftr0);
                flags = (m_last_ftr == 0U) ? hal::k_dma_flag_complete : hal::k_dma_flag_error;
                m_env->bus->write32(m_desc->base, k_int_clr, 1U);
                resolved = true;
                break;
            }
        }
        else if (cs == k_cs_stopped)
        {
            m_last_ftr = m_env->bus->read32(m_desc->base, k_ftr0);
            flags = (m_last_ftr == 0U) ? hal::k_dma_flag_complete : hal::k_dma_flag_error;
            m_env->bus->write32(m_desc->base, k_int_clr, 1U);
            resolved = true;
            break;
        }
        else if (cs >= k_cs_faulting)
        {
            m_last_ftr = m_env->bus->read32(m_desc->base, k_ftr0);
            flags = hal::k_dma_flag_error;
            if (stop() != hal::error::k_ok)
            {
                m_busy = true;
                m_buffer_unsafe = true;
                return hal::error::k_device_owned;
            }
            m_busy = true;
            resolved = true;
            break;
        }

        if (timeout_us > 0U && (m_env->clock->now_us() - start) >= timeout_us)
        {
            break;
        }
    }

    if (!resolved)
    {
        const std::int32_t kill_rc = stop();
        if (kill_rc != hal::error::k_ok)
        {
            m_busy = true;
            m_buffer_unsafe = true;
            return hal::error::k_device_owned;
        }
        if (m_dst_addr != 0U && m_active_count > 0U)
        {
            m_env->cache->invalidate_from_device(m_dst_addr, m_active_count);
        }
        return hal::error::k_timed_out;
    }

    finish_transfer(flags);
    return (flags == hal::k_dma_flag_complete) ? hal::error::k_ok : hal::error::k_io;
}

std::int32_t pl330_dma::start_blocking(std::uintptr_t src_addr, std::uintptr_t dst_addr,
                                       std::uint16_t count, hal::dma_callback_fn callback,
                                       void* arg, std::uint64_t timeout_us,
                                       std::uint32_t max_polls) noexcept
{
    const std::int32_t rc = start_async(src_addr, dst_addr, count, callback, arg);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    return wait_for_completion(timeout_us, max_polls);
}

std::int32_t pl330_dma::stop() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    // UG585 App. B.16 DBGINST0: bit[0]=1 targets channel thread (channel 0 in [10:8]),
    // [23:16]=0x01 encodes DMAKILL.
    const std::uint32_t kill_inst0 = (static_cast<std::uint32_t>(k_op_dmakill) << 16U) | 0x1U;
    const std::int32_t dbg_rc = exec_debug(kill_inst0, 0U);
    if (dbg_rc != hal::error::k_ok)
    {
        return dbg_rc;
    }

    const std::int32_t wait_rc = core::wait_register_bits(
        *m_env->bus, m_desc->base, k_cs0, 0xFU, k_cs_stopped, *m_env->clock, 100000U, 200000U);
    if (wait_rc != hal::error::k_ok)
    {
        return wait_rc;
    }
    m_env->bus->write32(m_desc->base, k_int_clr, 1U);
    m_busy = false;
    m_buffer_unsafe = false;
    m_cb = nullptr;
    m_cb_arg = nullptr;
    return wait_rc;
}

std::int32_t pl330_dma::release_buffer() noexcept
{
    if (!m_buffer_unsafe && !m_busy)
    {
        return hal::error::k_ok;
    }
    const std::int32_t rc = stop();
    if (rc != hal::error::k_ok)
    {
        m_buffer_unsafe = true;
        return hal::error::k_device_owned;
    }
    return hal::error::k_ok;
}

bool pl330_dma::is_busy() const noexcept
{
    return m_busy;
}

std::uint16_t pl330_dma::remaining() const noexcept
{
    return m_busy ? m_active_count : 0U;
}

std::uint32_t pl330_dma::last_fault_status() const noexcept
{
    return m_last_ftr;
}

std::size_t pl330_dma::program_size() const noexcept
{
    return m_prog_len;
}

const std::array<std::uint8_t, pl330_dma::k_program_capacity>&
pl330_dma::program_bytes() const noexcept
{
    return m_prog;
}

void pl330_dma::enable_interrupts() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return;
    }
    m_irq_armed = true;
    m_env->bus->write32(m_desc->base, k_int_en, 0xFFU);
    m_env->irqs->enable_line(m_desc->event0_gic_id, k_gic_priority);
    m_env->irqs->enable_line(m_desc->abort_gic_id, k_gic_priority);
}

void pl330_dma::disable_interrupts() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return;
    }
    m_irq_armed = false;
    m_env->bus->write32(m_desc->base, k_int_en, 0U);
    m_env->irqs->disable_line(m_desc->event0_gic_id);
    m_env->irqs->disable_line(m_desc->abort_gic_id);
}

void pl330_dma::clear_interrupts() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return;
    }
    m_env->bus->write32(m_desc->base, k_int_clr, 0xFFU);
}

bool pl330_dma::handle_irq_by_gic_id(std::uint32_t gic_id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !m_irq_armed)
    {
        return false;
    }
    if (gic_id != m_desc->event0_gic_id && gic_id != m_desc->abort_gic_id)
    {
        return false;
    }

    const std::uint32_t st = m_env->bus->read32(m_desc->base, k_int_status);
    m_env->bus->write32(m_desc->base, k_int_clr, st);
    m_last_ftr = m_env->bus->read32(m_desc->base, k_ftr0);

    const bool abort = gic_id == m_desc->abort_gic_id || m_last_ftr != 0U;
    const std::uint8_t flags = abort ? hal::k_dma_flag_error : hal::k_dma_flag_complete;
    m_irq_flags = flags;
    m_irq_done = true;
    if (abort && stop() != hal::error::k_ok)
    {
        m_busy = true;
        m_buffer_unsafe = true;
        return true;
    }
    if (abort)
    {
        m_busy = true;
    }
    finish_transfer(flags);
    return true;
}

} // namespace hephaestus::drivers
