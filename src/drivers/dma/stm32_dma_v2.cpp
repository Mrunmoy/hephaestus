// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── STM32 DMA v2 registers (RM0033 §9 / RM0090 §10) ──────────
constexpr std::uint32_t k_lisr = 0x00U;
constexpr std::uint32_t k_hisr = 0x04U;
constexpr std::uint32_t k_lifcr = 0x08U;
constexpr std::uint32_t k_hifcr = 0x0CU;

constexpr std::uint32_t k_sx_cr = 0x00U;
constexpr std::uint32_t k_sx_ndtr = 0x04U;
constexpr std::uint32_t k_sx_par = 0x08U;
constexpr std::uint32_t k_sx_m0ar = 0x0CU;
constexpr std::uint32_t k_sx_fcr = 0x14U;

constexpr std::uint32_t k_cr_en = 1U << 0U;
constexpr std::uint32_t k_cr_dmeie = 1U << 1U;
constexpr std::uint32_t k_cr_teie = 1U << 2U;
constexpr std::uint32_t k_cr_htie = 1U << 3U;
constexpr std::uint32_t k_cr_tcie = 1U << 4U;
constexpr std::uint32_t k_cr_pfctrl = 1U << 5U;
constexpr std::uint32_t k_cr_dir_shift = 6U;
constexpr std::uint32_t k_cr_circ = 1U << 8U;
constexpr std::uint32_t k_cr_pinc = 1U << 9U;
constexpr std::uint32_t k_cr_minc = 1U << 10U;
constexpr std::uint32_t k_cr_psize_shift = 11U;
constexpr std::uint32_t k_cr_msize_shift = 13U;
constexpr std::uint32_t k_cr_pl_shift = 16U;
constexpr std::uint32_t k_cr_chsel_shift = 25U;

constexpr std::uint32_t k_dmeif_off = 2U;
constexpr std::uint32_t k_teif_off = 3U;
constexpr std::uint32_t k_htif_off = 4U;
constexpr std::uint32_t k_tcif_off = 5U;

constexpr std::uint32_t k_fcr_dmdis_half_full = 0x21U; // DMDIS=1, FTH=01 (1/2 FIFO)
constexpr std::uint8_t k_dma_nvic_priority = 0x60U;

constexpr std::array<std::uint32_t, 4U> k_stream_bit_offsets{{0U, 6U, 16U, 22U}};
constexpr std::array<std::uint8_t, 8U> k_dma1_irqs{{11U, 12U, 13U, 14U, 15U, 16U, 17U, 47U}};
constexpr std::array<std::uint8_t, 8U> k_dma2_irqs{{56U, 57U, 58U, 59U, 60U, 68U, 69U, 70U}};

[[nodiscard]] std::uint32_t stream_offset(std::uint8_t stream_idx) noexcept
{
    return 0x10U + (static_cast<std::uint32_t>(stream_idx) * 0x18U);
}

[[nodiscard]] std::size_t element_bytes(hal::dma_data_size sz) noexcept
{
    switch (sz)
    {
        case hal::dma_data_size::half_word: return 2U;
        case hal::dma_data_size::word: return 4U;
        default: return 1U;
    }
}

// Each half of a circular or half-transfer buffer is a separate CPU window.
// A 96-byte buffer aligned to 32 bytes has 48-byte halves, and 48 is not a
// cache line. Whole-buffer alignment does not make those windows legal.
[[nodiscard]] bool split_halves_visible(std::uintptr_t addr, std::size_t bytes,
                                        hal::dma_data_size memory_size,
                                        std::size_t line_bytes) noexcept
{
    if (bytes < 2U || (bytes % 2U) != 0U)
    {
        return false;
    }
    const std::size_t elem = element_bytes(memory_size);
    const std::size_t half = bytes / 2U;
    if (elem == 0U || (half % elem) != 0U)
    {
        return false;
    }
    return range_owns_cache_lines(addr, half, line_bytes) &&
           range_owns_cache_lines(addr + half, half, line_bytes);
}

} // namespace

const stm32_dma_v2_descriptor k_stm32f207_dma_desc{0x40026000U, 0x40026400U, k_dma1_irqs,
                                                   k_dma2_irqs};
const stm32_dma_v2_descriptor k_stm32f407_dma_desc{0x40026000U, 0x40026400U, k_dma1_irqs,
                                                   k_dma2_irqs};
// RM0385 §8: F7 DMA1/DMA2 keep the F4 bases, IRQs, and CHSEL[2:0] request map. Only DMA2 can
// do memory-to-memory (RM0385 §8.3.6), like F4.
const stm32_dma_v2_descriptor k_stm32f746_dma_desc{0x40026000U, 0x40026400U, k_dma1_irqs,
                                                   k_dma2_irqs};
// RM0433 §2.3: DMA1 0x40020000, DMA2 0x40020400, DMAMUX1 0x40020800.
// IRQ numbers match hw_tests/startup/stm32h743iit6/startup.s (DMA1 stream0 = IRQ 11).
const stm32_dma_v2_descriptor k_stm32h743_dma_desc{0x40020000U, 0x40020400U, k_dma1_irqs,
                                                   k_dma2_irqs, 0x40020800U, true};

stm32_dma_v2::stm32_dma_v2(const stm32_dma_v2_descriptor& desc, core::environment& env,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_dma_v2::valid_controller(hal::dma_controller c) noexcept
{
    return static_cast<std::uint8_t>(c) <= 1U;
}

bool stm32_dma_v2::valid_stream(hal::dma_stream s) noexcept
{
    return static_cast<std::uint8_t>(s) < 8U;
}

std::size_t stm32_dma_v2::slot_index(std::uint8_t ctrl, std::uint8_t stream) noexcept
{
    return static_cast<std::size_t>(ctrl) * 8U + static_cast<std::size_t>(stream);
}

std::uintptr_t stm32_dma_v2::controller_base(hal::dma_controller c) const noexcept
{
    return (c == hal::dma_controller::dma1) ? m_desc->dma1_base : m_desc->dma2_base;
}

std::uint8_t stm32_dma_v2::irq_number(std::uint8_t ctrl, std::uint8_t stream) const noexcept
{
    return (ctrl == 0U) ? m_desc->dma1_irqs[stream] : m_desc->dma2_irqs[stream];
}

void stm32_dma_v2::clear_hw_flags(std::uintptr_t base, std::uint8_t stream_idx) noexcept
{
    const std::uint32_t shift = k_stream_bit_offsets[stream_idx & 0x03U];
    const std::uint32_t mask = 0x3DU << shift; // FEIF, DMEIF, TEIF, HTIF, TCIF
    m_env->bus->write32(base, (stream_idx < 4U) ? k_lifcr : k_hifcr, mask);
}

std::int32_t stm32_dma_v2::disable_stream_hw(std::uintptr_t base, std::uint8_t stream_idx) noexcept
{
    const std::uint32_t cr_off = stream_offset(stream_idx) + k_sx_cr;
    m_env->bus->clear_bits32(base, cr_off, k_cr_en);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return core::wait_register_bits(*m_env->bus, base, cr_off, k_cr_en, 0U, *m_env->clock, 100000U,
                                    k_default_max_polls);
}

std::int32_t stm32_dma_v2::init_stream(const hal::dma_config& config) noexcept
{
    const bool uses_dmamux = m_desc != nullptr && m_desc->dmamux1_base != 0U;
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(config.controller) || !valid_stream(config.stream) ||
        (!uses_dmamux && static_cast<std::uint8_t>(config.channel) > 7U) ||
        (uses_dmamux && config.dmamux_request > 127U))
    {
        return hal::error::k_invalid;
    }

    // RM0090 §10.3.1: only DMA2 does memory-to-memory. RM0433 §15.3 allows both controllers.
    if (config.controller == hal::dma_controller::dma1 &&
        config.direction == hal::dma_direction::memory_to_memory && !m_desc->dma1_m2m)
    {
        return hal::error::k_no_sys;
    }
    // RM0433 §17.6.1: a peripheral stream needs a non-zero DMAREQ_ID. Zero means no request.
    if (uses_dmamux && config.direction != hal::dma_direction::memory_to_memory &&
        config.dmamux_request == 0U)
    {
        return hal::error::k_invalid;
    }

    // RM0090 §10.3.7: Circular mode is prohibited for memory-to-memory transfers.
    if (config.direction == hal::dma_direction::memory_to_memory && config.circular)
    {
        return hal::error::k_invalid;
    }

    const auto ctrl_idx = static_cast<std::uint8_t>(config.controller);
    const auto stream_idx = static_cast<std::uint8_t>(config.stream);
    const std::size_t slot = slot_index(ctrl_idx, stream_idx);

    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(slot, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(slot, m_owner_id, m_env->domain);
            if (acq != hal::error::k_ok)
            {
                return acq;
            }
            acquired_now = true;
        }
    }

    const std::uint32_t clk_token = clock_token_dma(config.controller);
    std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
    // RM0433 RCC AHB1ENR bit 0: DMA1EN clocks DMA1 and DMAMUX1 together.
    if (uses_dmamux && config.controller == hal::dma_controller::dma2 &&
        (clk_rc == hal::error::k_ok || clk_rc == hal::error::k_no_entry))
    {
        clk_rc = m_env->clocks->enable_peripheral(clock_token_dma(hal::dma_controller::dma1));
    }
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(slot, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    const std::uintptr_t base = controller_base(config.controller);
    m_env->bus->clear_bus_fault();
    const std::int32_t dis_rc = disable_stream_hw(base, stream_idx);
    if (dis_rc != hal::error::k_ok)
    {
        // EN did not drop, or the disable store faulted. Keep the slot so
        // another owner cannot program a stream we could not quiesce.
        m_streams[ctrl_idx][stream_idx].held = true;
        return hal::error::k_device_owned;
    }

    clear_hw_flags(base, stream_idx);

    std::uint32_t cr = 0U;
    if (uses_dmamux)
    {
        // RM0433 §15.5.5: SxCR[31:25] are reserved. Route the request through DMAMUX1_CxCR.
        const std::uint32_t mux_ch =
            (static_cast<std::uint32_t>(ctrl_idx) * 8U) + static_cast<std::uint32_t>(stream_idx);
        m_env->bus->write32(m_desc->dmamux1_base, mux_ch * 4U,
                            static_cast<std::uint32_t>(config.dmamux_request) & 0x7FU);
    }
    else
    {
        cr |= (static_cast<std::uint32_t>(config.channel) << k_cr_chsel_shift);
    }
    cr |= (static_cast<std::uint32_t>(config.direction) << k_cr_dir_shift);
    cr |= (static_cast<std::uint32_t>(config.peripheral_size) << k_cr_psize_shift);
    cr |= (static_cast<std::uint32_t>(config.memory_size) << k_cr_msize_shift);
    cr |= (static_cast<std::uint32_t>(config.priority) << k_cr_pl_shift);
    if (config.peripheral_increment)
    {
        cr |= k_cr_pinc;
    }
    if (config.memory_increment)
    {
        cr |= k_cr_minc;
    }
    if (config.circular)
    {
        cr |= k_cr_circ;
    }
    if (config.peripheral_flow)
    {
        cr |= k_cr_pfctrl;
    }

    const std::uint32_t soff = stream_offset(stream_idx);
    m_env->bus->write32(base, soff + k_sx_cr, cr);
    m_env->bus->write32(base, soff + k_sx_fcr, k_fcr_dmdis_half_full);

    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(slot, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_io;
    }

    stream_state& st = m_streams[ctrl_idx][stream_idx];
    st.direction = config.direction;
    st.peripheral_size = config.peripheral_size;
    st.memory_size = config.memory_size;
    st.memory_increment = config.memory_increment;
    st.peripheral_increment = config.peripheral_increment;
    st.half_transfer_interrupt = config.half_transfer_interrupt;
    st.circular = config.circular;
    st.callback = nullptr;
    st.arg = nullptr;
    st.initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_dma_v2::deinit_stream(hal::dma_controller controller,
                                         hal::dma_stream stream) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return hal::error::k_invalid;
    }

    const auto ctrl_idx = static_cast<std::uint8_t>(controller);
    const auto stream_idx = static_cast<std::uint8_t>(stream);
    const std::size_t slot = slot_index(ctrl_idx, stream_idx);
    if (m_ownership != nullptr && m_ownership->verify_owner(slot, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    const std::int32_t rc = stop_stream(controller, stream);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_streams[ctrl_idx][stream_idx] = stream_state{};
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(slot, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_dma_v2::start_transfer(hal::dma_controller controller, hal::dma_stream stream,
                                          std::uintptr_t peripheral_addr,
                                          std::uintptr_t memory_addr, std::uint16_t count,
                                          hal::dma_callback_fn callback, void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream) || count == 0U ||
        peripheral_addr == 0U || memory_addr == 0U)
    {
        return hal::error::k_invalid;
    }

    const auto ctrl_idx = static_cast<std::uint8_t>(controller);
    const auto stream_idx = static_cast<std::uint8_t>(stream);
    if (m_ownership != nullptr &&
        m_ownership->verify_owner(slot_index(ctrl_idx, stream_idx), m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    const std::uintptr_t base = controller_base(controller);
    const std::uint32_t soff = stream_offset(stream_idx);

    const core::irq_lock_guard lock(*m_env->irq_guard);
    if (m_streams[ctrl_idx][stream_idx].held)
    {
        return hal::error::k_device_owned;
    }
    const std::uint32_t cr_before = m_env->bus->read32(base, soff + k_sx_cr);
    if (m_env->bus->had_bus_fault())
    {
        m_streams[ctrl_idx][stream_idx].held = true;
        return hal::error::k_device_owned;
    }
    if ((cr_before & k_cr_en) != 0U)
    {
        return hal::error::k_busy;
    }

    stream_state& st = m_streams[ctrl_idx][stream_idx];
    st.callback = callback;
    st.arg = arg;

    // A side that does not increment touches one element whatever the count (the dummy byte of
    // a half-duplex SPI transfer, for example). Sizing it as count elements would maintain memory
    // the caller never handed over; instead the fixed address must own its whole cache line, and
    // only that line is maintained.
    const std::size_t line = m_env->cache->maintenance_line_bytes();
    const auto side_bytes = [count, line](bool increment, hal::dma_data_size size) noexcept
    {
        const std::size_t element = element_bytes(size);
        return increment ? static_cast<std::size_t>(count) * element
                         : (element > line ? element : line);
    };
    const std::size_t periph_bytes = side_bytes(st.peripheral_increment, st.peripheral_size);
    const std::size_t mem_bytes = side_bytes(st.memory_increment, st.memory_size);
    if (!range_owns_cache_lines(memory_addr, mem_bytes, line) ||
        (st.direction == hal::dma_direction::memory_to_memory &&
         !range_owns_cache_lines(peripheral_addr, periph_bytes, line)))
    {
        return hal::error::k_invalid;
    }
    if ((st.circular || st.half_transfer_interrupt) &&
        !split_halves_visible(memory_addr, mem_bytes, st.memory_size, line))
    {
        return hal::error::k_invalid;
    }
    if (st.direction == hal::dma_direction::memory_to_memory)
    {
        m_env->cache->clean_for_device(peripheral_addr, periph_bytes);
        m_env->cache->invalidate_from_device(memory_addr, mem_bytes);
    }
    else if (st.direction == hal::dma_direction::memory_to_periph)
    {
        m_env->cache->clean_for_device(memory_addr, mem_bytes);
    }
    else
    {
        m_env->cache->invalidate_from_device(memory_addr, mem_bytes);
    }
    st.memory_addr = memory_addr;
    st.memory_bytes = mem_bytes;
    st.invalidate_on_done = st.direction != hal::dma_direction::memory_to_periph;
    m_env->cache->data_sync_barrier();

    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, soff + k_sx_par, static_cast<std::uint32_t>(peripheral_addr));
    m_env->bus->write32(base, soff + k_sx_m0ar, static_cast<std::uint32_t>(memory_addr));
    m_env->bus->write32(base, soff + k_sx_ndtr, count);
    clear_hw_flags(base, stream_idx);

    std::uint32_t cr = m_env->bus->read32(base, soff + k_sx_cr);
    cr |= (k_cr_tcie | k_cr_teie | k_cr_dmeie);
    if (st.half_transfer_interrupt)
    {
        cr |= k_cr_htie;
    }
    cr |= k_cr_en;
    m_env->bus->write32(base, soff + k_sx_cr, cr);

    if (m_env->bus->had_bus_fault())
    {
        // The enable store may have retired. k_io is legal only after EN is
        // observed clear, because that is the result that releases the buffer.
        m_env->bus->clear_bus_fault();
        const std::int32_t dis = disable_stream_hw(base, stream_idx);
        const bool en_left = (m_env->bus->read32(base, soff + k_sx_cr) & k_cr_en) != 0U;
        if (dis != hal::error::k_ok || m_env->bus->had_bus_fault() || en_left)
        {
            st.held = true;
            return hal::error::k_device_owned;
        }
        st.callback = nullptr;
        st.arg = nullptr;
        st.memory_addr = 0U;
        st.memory_bytes = 0U;
        st.invalidate_on_done = false;
        return hal::error::k_io;
    }

    if (callback != nullptr)
    {
        m_env->irqs->enable_line(irq_number(ctrl_idx, stream_idx), k_dma_nvic_priority);
    }

    return hal::error::k_ok;
}

std::int32_t stm32_dma_v2::stop_stream(hal::dma_controller controller,
                                       hal::dma_stream stream) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return hal::error::k_invalid;
    }

    const auto ctrl_idx = static_cast<std::uint8_t>(controller);
    const auto stream_idx = static_cast<std::uint8_t>(stream);
    const std::uintptr_t base = controller_base(controller);

    m_env->bus->clear_bus_fault();
    const std::int32_t rc = disable_stream_hw(base, stream_idx);
    clear_hw_flags(base, stream_idx);
    m_env->irqs->disable_line(irq_number(ctrl_idx, stream_idx));
    if (m_env->bus->had_bus_fault() || rc != hal::error::k_ok)
    {
        m_streams[ctrl_idx][stream_idx].held = true;
        return hal::error::k_device_owned;
    }
    m_streams[ctrl_idx][stream_idx].held = false;
    return hal::error::k_ok;
}

std::int32_t stm32_dma_v2::release_stream(hal::dma_controller controller,
                                          hal::dma_stream stream) noexcept
{
    return stop_stream(controller, stream);
}

bool stm32_dma_v2::is_busy(hal::dma_controller controller, hal::dma_stream stream) const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return false;
    }
    const std::uintptr_t base = controller_base(controller);
    const std::uint32_t soff = stream_offset(static_cast<std::uint8_t>(stream));
    return (m_env->bus->read32(base, soff + k_sx_cr) & k_cr_en) != 0U;
}

std::uint16_t stm32_dma_v2::remaining(hal::dma_controller controller,
                                      hal::dma_stream stream) const noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return 0U;
    }
    const std::uintptr_t base = controller_base(controller);
    const std::uint32_t soff = stream_offset(static_cast<std::uint8_t>(stream));
    return static_cast<std::uint16_t>(m_env->bus->read32(base, soff + k_sx_ndtr) & 0xFFFFU);
}

std::int32_t stm32_dma_v2::enable_interrupt(hal::dma_controller controller,
                                            hal::dma_stream stream) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return hal::error::k_invalid;
    }
    const auto ctrl_idx = static_cast<std::uint8_t>(controller);
    const auto stream_idx = static_cast<std::uint8_t>(stream);
    const std::uintptr_t base = controller_base(controller);
    const std::uint32_t soff = stream_offset(stream_idx);

    const core::irq_lock_guard lock(*m_env->irq_guard);
    std::uint32_t mask = k_cr_tcie | k_cr_teie | k_cr_dmeie;
    if (m_streams[ctrl_idx][stream_idx].half_transfer_interrupt)
    {
        mask |= k_cr_htie;
    }
    m_env->bus->set_bits32(base, soff + k_sx_cr, mask);
    m_env->irqs->enable_line(irq_number(ctrl_idx, stream_idx), k_dma_nvic_priority);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_dma_v2::disable_interrupt(hal::dma_controller controller,
                                             hal::dma_stream stream) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || !valid_stream(stream))
    {
        return hal::error::k_invalid;
    }
    const auto ctrl_idx = static_cast<std::uint8_t>(controller);
    const auto stream_idx = static_cast<std::uint8_t>(stream);
    const std::uintptr_t base = controller_base(controller);
    const std::uint32_t soff = stream_offset(stream_idx);

    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bits32(base, soff + k_sx_cr, k_cr_tcie | k_cr_teie | k_cr_dmeie | k_cr_htie);
    m_env->irqs->disable_line(irq_number(ctrl_idx, stream_idx));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_dma_v2::clear_flags(hal::dma_controller controller,
                                       std::uint8_t stream_idx) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        !valid_controller(controller) || stream_idx >= 8U)
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    clear_hw_flags(controller_base(controller), stream_idx);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void stm32_dma_v2::handle_irq(std::uint8_t controller_idx, std::uint8_t stream_idx) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || controller_idx > 1U ||
        stream_idx >= 8U)
    {
        return;
    }

    const std::uintptr_t base = (controller_idx == 0U) ? m_desc->dma1_base : m_desc->dma2_base;
    const std::uint32_t shift = k_stream_bit_offsets[stream_idx & 0x03U];
    const std::uint32_t status = m_env->bus->read32(base, (stream_idx < 4U) ? k_lisr : k_hisr);

    std::uint8_t flags = 0U;
    if ((status & (1U << (shift + k_htif_off))) != 0U)
    {
        flags |= hal::k_dma_flag_half;
    }
    if ((status & (1U << (shift + k_tcif_off))) != 0U)
    {
        flags |= hal::k_dma_flag_complete;
    }
    const bool saw_error =
        (status & ((1U << (shift + k_teif_off)) | (1U << (shift + k_dmeif_off)))) != 0U;
    if (saw_error)
    {
        flags |= hal::k_dma_flag_error;
    }
    const std::uint32_t soff = stream_offset(stream_idx);
    stream_state& st_mut = m_streams[controller_idx][stream_idx];
    // Lifecycle follows the enable bit. Cache maintenance is a separate step and
    // does not run for memory-to-peripheral (the CPU already owns the bytes it wrote).
    bool en_set = (m_env->bus->read32(base, soff + k_sx_cr) & k_cr_en) != 0U;
    if (saw_error && en_set)
    {
        if (disable_stream_hw(base, stream_idx) != hal::error::k_ok)
        {
            en_set = true;
        }
        else
        {
            en_set = (m_env->bus->read32(base, soff + k_sx_cr) & k_cr_en) != 0U;
        }
    }
    const std::size_t line = m_env->cache->maintenance_line_bytes();
    const bool split_visible =
        split_halves_visible(st_mut.memory_addr, st_mut.memory_bytes, st_mut.memory_size, line);
    const bool progress_window = st_mut.circular || st_mut.half_transfer_interrupt;
    const bool saw_progress =
        ((flags & hal::k_dma_flag_half) != 0U) || ((flags & hal::k_dma_flag_complete) != 0U);
    if (en_set)
    {
        // EN is still set, so the caller does not own the buffer.
        if (saw_error)
        {
            flags = hal::k_dma_flag_held;
            st_mut.held = true;
        }
        else if (progress_window && saw_progress && !split_visible)
        {
            flags = hal::k_dma_flag_held;
            st_mut.held = true;
        }
        else if (progress_window && saw_progress)
        {
            if (st_mut.invalidate_on_done && st_mut.memory_addr != 0U && st_mut.memory_bytes >= 2U)
            {
                const std::size_t half = st_mut.memory_bytes / 2U;
                if ((flags & hal::k_dma_flag_half) != 0U)
                {
                    m_env->cache->invalidate_from_device(st_mut.memory_addr, half);
                }
                if ((flags & hal::k_dma_flag_complete) != 0U)
                {
                    m_env->cache->invalidate_from_device(st_mut.memory_addr + half, half);
                }
                m_env->cache->data_sync_barrier();
            }
            if ((flags & hal::k_dma_flag_complete) != 0U)
            {
                flags = static_cast<std::uint8_t>((flags & ~hal::k_dma_flag_complete) |
                                                  hal::k_dma_flag_full);
            }
        }
        else
        {
            flags = static_cast<std::uint8_t>(flags & ~hal::k_dma_flag_complete);
        }
    }
    else if ((flags & hal::k_dma_flag_complete) != 0U && st_mut.invalidate_on_done &&
             st_mut.memory_addr != 0U && st_mut.memory_bytes != 0U)
    {
        m_env->cache->invalidate_from_device(st_mut.memory_addr, st_mut.memory_bytes);
        m_env->cache->data_sync_barrier();
        st_mut.invalidate_on_done = false;
    }

    clear_hw_flags(base, stream_idx);
    const stream_state& st = st_mut;
    if (st.callback != nullptr && flags != 0U)
    {
        st.callback(st.arg, flags);
    }
}

} // namespace hephaestus::drivers
