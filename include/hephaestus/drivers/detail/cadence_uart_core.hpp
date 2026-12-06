// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file cadence_uart_core.hpp
/// @brief Inline Cadence UART core shared between hephaestus::drivers and standalone Zynq
///        user-space wrappers (`userapps/uart1-owner`) without extra archive link dependencies.

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/core/ring_buffer.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/uart.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers::detail
{

inline constexpr std::uint32_t k_cadence_uart_cr = 0x00U;
inline constexpr std::uint32_t k_cadence_uart_mr = 0x04U;
inline constexpr std::uint32_t k_cadence_uart_ier = 0x08U;
inline constexpr std::uint32_t k_cadence_uart_idr = 0x0CU;
inline constexpr std::uint32_t k_cadence_uart_isr = 0x14U;
inline constexpr std::uint32_t k_cadence_uart_brgr = 0x18U;
inline constexpr std::uint32_t k_cadence_uart_rx_wm = 0x20U;
inline constexpr std::uint32_t k_cadence_uart_sr = 0x2CU;
inline constexpr std::uint32_t k_cadence_uart_fifo = 0x30U;
inline constexpr std::uint32_t k_cadence_uart_bdiv = 0x34U;

inline constexpr std::uint32_t k_cadence_cr_rx_res = 1U << 0U;
inline constexpr std::uint32_t k_cadence_cr_tx_res = 1U << 1U;
inline constexpr std::uint32_t k_cadence_cr_rx_en = 1U << 2U;
inline constexpr std::uint32_t k_cadence_cr_rx_dis = 1U << 3U;
inline constexpr std::uint32_t k_cadence_cr_tx_en = 1U << 4U;
inline constexpr std::uint32_t k_cadence_cr_tx_dis = 1U << 5U;

inline constexpr std::uint32_t k_cadence_mr_chrl_7bit = 0x2U << 1U;
inline constexpr std::uint32_t k_cadence_mr_chrl_6bit = 0x3U << 1U;
inline constexpr std::uint32_t k_cadence_mr_par_even = 0x0U << 3U;
inline constexpr std::uint32_t k_cadence_mr_par_none = 0x4U << 3U;
inline constexpr std::uint32_t k_cadence_mr_nbstop_2 = 0x2U << 6U;
inline constexpr std::uint32_t k_cadence_mr_chmode_local = 0x2U << 8U;

inline constexpr std::uint32_t k_cadence_isr_rx_trig = 1U << 0U;
inline constexpr std::uint32_t k_cadence_isr_tx_empty = 1U << 3U;
inline constexpr std::uint32_t k_cadence_isr_rovr = 1U << 5U;
inline constexpr std::uint32_t k_cadence_isr_timeout = 1U << 8U;

inline constexpr std::uint32_t k_cadence_sr_rx_empty = 1U << 1U;
inline constexpr std::uint32_t k_cadence_sr_tx_empty = 1U << 3U;
inline constexpr std::uint32_t k_cadence_sr_tx_full = 1U << 4U;

inline constexpr std::uint32_t k_cadence_default_bdiv = 4U;
inline constexpr std::uint32_t k_cadence_default_max_polls = 2000000U;

struct cadence_uart_state
{
    core::spsc_ring_buffer<std::uint8_t, 64U> rx_ring{};
    core::spsc_ring_buffer<std::uint8_t, 256U> tx_ring{};
    hal::uart_rx_notify_fn notify_fn{nullptr};
    void* notify_arg{nullptr};
    std::uint32_t rx_overrun_count{0U};
    bool rx_irq_enabled{false};
    bool tx_gic_armed{false};
    bool initialized{false};
};

[[nodiscard]] inline std::int32_t cadence_wait_sr_clear(core::mmio_bus& bus, std::uintptr_t base,
                                                        std::uint32_t mask,
                                                        core::monotonic_clock& clock,
                                                        std::uint64_t timeout_us,
                                                        std::uint32_t max_polls) noexcept
{
    bus.clear_bus_fault();
    const std::uint64_t start = clock.now_us();
    for (std::uint32_t i = 0U; i < max_polls; ++i)
    {
        const std::uint32_t sr = bus.read32(base, k_cadence_uart_sr);
        if (bus.had_bus_fault())
        {
            return hal::error::k_io;
        }
        if ((sr & mask) == 0U)
        {
            return hal::error::k_ok;
        }
        if (timeout_us > 0U && (clock.now_us() - start) >= timeout_us)
        {
            return hal::error::k_timed_out;
        }
    }
    return hal::error::k_timed_out;
}

[[nodiscard]] inline std::int32_t cadence_uart_configure(core::mmio_bus& bus, std::uintptr_t base,
                                                         const hal::uart_config& config,
                                                         std::uint32_t ref_clk_hz,
                                                         cadence_uart_state& state) noexcept
{
    if (config.baud_rate == 0U || ref_clk_hz == 0U)
    {
        return hal::error::k_invalid;
    }
    if (config.word_length < 6U || config.word_length > 8U)
    {
        return hal::error::k_invalid;
    }
    if (config.stop_bits != 1U && config.stop_bits != 2U)
    {
        return hal::error::k_invalid;
    }

    // Solve BDIV in [4..255] so CD fits 16-bit BRGR (UG585 §19.2.3).
    std::uint32_t chosen_bdiv = k_cadence_default_bdiv;
    std::uint64_t chosen_cd = 0U;
    for (std::uint32_t bdiv = k_cadence_default_bdiv; bdiv <= 255U; ++bdiv)
    {
        const std::uint64_t denom =
            static_cast<std::uint64_t>(config.baud_rate) * static_cast<std::uint64_t>(bdiv + 1U);
        const std::uint64_t cd = (static_cast<std::uint64_t>(ref_clk_hz) + (denom / 2U)) / denom;
        if (cd >= 1U && cd <= 65535U)
        {
            chosen_bdiv = bdiv;
            chosen_cd = cd;
            break;
        }
    }
    if (chosen_cd == 0U)
    {
        return hal::error::k_invalid;
    }

    std::uint32_t mr = config.parity_enable ? k_cadence_mr_par_even : k_cadence_mr_par_none;
    if (config.word_length == 7U)
    {
        mr |= k_cadence_mr_chrl_7bit;
    }
    else if (config.word_length == 6U)
    {
        mr |= k_cadence_mr_chrl_6bit;
    }
    if (config.stop_bits == 2U)
    {
        mr |= k_cadence_mr_nbstop_2;
    }
    if (config.local_loopback)
    {
        mr |= k_cadence_mr_chmode_local;
    }

    bus.clear_bus_fault();
    bus.write32(base, k_cadence_uart_cr, k_cadence_cr_tx_dis | k_cadence_cr_rx_dis);
    bus.write32(base, k_cadence_uart_cr, k_cadence_cr_tx_res | k_cadence_cr_rx_res);
    bus.write32(base, k_cadence_uart_bdiv, chosen_bdiv);
    bus.write32(base, k_cadence_uart_brgr, static_cast<std::uint32_t>(chosen_cd));
    bus.write32(base, k_cadence_uart_mr, mr);
    bus.write32(base, k_cadence_uart_cr, k_cadence_cr_tx_en | k_cadence_cr_rx_en);
    if (bus.had_bus_fault())
    {
        return hal::error::k_io;
    }

    state.rx_ring.reset();
    state.tx_ring.reset();
    state.rx_overrun_count = 0U;
    state.initialized = true;
    return hal::error::k_ok;
}

inline void cadence_pump_tx_locked(core::mmio_bus& bus, core::irq_controller& irqs,
                                   std::uintptr_t base, std::uint32_t gic_id,
                                   cadence_uart_state& state) noexcept
{
    std::uint8_t byte = 0U;
    while (!state.tx_ring.empty() &&
           (bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_tx_full) == 0U)
    {
        if (!state.tx_ring.try_pop(byte))
        {
            break;
        }
        bus.write32(base, k_cadence_uart_fifo, byte);
    }

    if (!state.tx_ring.empty())
    {
        bus.write32(base, k_cadence_uart_ier, k_cadence_isr_tx_empty);
        if (!state.tx_gic_armed)
        {
            irqs.enable_line(gic_id, 0xA0U);
            state.tx_gic_armed = true;
        }
    }
    else
    {
        bus.write32(base, k_cadence_uart_idr, k_cadence_isr_tx_empty);
    }
}

[[nodiscard]] inline std::int32_t
cadence_uart_write(core::mmio_bus& bus, core::irq_guard_policy& irq_guard,
                   core::irq_controller& irqs, core::monotonic_clock& clock, std::uintptr_t base,
                   std::uint32_t gic_id, cadence_uart_state& state, const char* data,
                   std::size_t length, bool caller_irqs_masked, std::uint64_t timeout_us = 100000U,
                   std::uint32_t max_polls = k_cadence_default_max_polls) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (data == nullptr)
    {
        return hal::error::k_invalid;
    }

    bus.clear_bus_fault();
    std::size_t off = 0U;
    while (off < length)
    {
        bool waiting = false;
        {
            const core::irq_lock_guard lock(irq_guard);
            while (off < length && state.tx_ring.try_push(static_cast<std::uint8_t>(data[off])))
            {
                ++off;
            }
            cadence_pump_tx_locked(bus, irqs, base, gic_id, state);
            waiting = (off < length);
        }
        if (bus.had_bus_fault())
        {
            return hal::error::k_io;
        }
        if (!waiting)
        {
            break;
        }
        if (caller_irqs_masked)
        {
            const std::int32_t rc = cadence_wait_sr_clear(bus, base, k_cadence_sr_tx_full, clock,
                                                          timeout_us, max_polls);
            if (rc != hal::error::k_ok)
            {
                return rc;
            }
            continue;
        }
        std::uint32_t spin = 0U;
        const std::uint64_t start = clock.now_us();
        while (state.tx_ring.full())
        {
            {
                const core::irq_lock_guard nested(irq_guard);
                cadence_pump_tx_locked(bus, irqs, base, gic_id, state);
            }
            if (bus.had_bus_fault())
            {
                return hal::error::k_io;
            }
            if (!state.tx_ring.full())
            {
                break;
            }
            if ((bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_tx_full) != 0U)
            {
                const std::int32_t rc = cadence_wait_sr_clear(bus, base, k_cadence_sr_tx_full,
                                                              clock, timeout_us, max_polls);
                if (rc != hal::error::k_ok)
                {
                    return rc;
                }
            }
            ++spin;
            if (spin >= max_polls || (timeout_us > 0U && (clock.now_us() - start) >= timeout_us))
            {
                return hal::error::k_timed_out;
            }
        }
    }

    // Drain remaining ring bytes with bounded polling so console bursts never stall forever.
    std::uint32_t drain_spin = 0U;
    const std::uint64_t drain_start = clock.now_us();
    while (!state.tx_ring.empty())
    {
        {
            const core::irq_lock_guard nested(irq_guard);
            cadence_pump_tx_locked(bus, irqs, base, gic_id, state);
        }
        if (bus.had_bus_fault())
        {
            return hal::error::k_io;
        }
        if (state.tx_ring.empty())
        {
            break;
        }
        if ((bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_tx_full) != 0U)
        {
            const std::int32_t rc = cadence_wait_sr_clear(bus, base, k_cadence_sr_tx_full, clock,
                                                          timeout_us, max_polls);
            if (rc != hal::error::k_ok)
            {
                return rc;
            }
        }
        ++drain_spin;
        if (drain_spin >= max_polls ||
            (timeout_us > 0U && (clock.now_us() - drain_start) >= timeout_us))
        {
            return hal::error::k_timed_out;
        }
    }
    return hal::error::k_ok;
}

[[nodiscard]] inline std::int32_t
cadence_uart_get_char(core::mmio_bus& bus, core::monotonic_clock& clock, std::uintptr_t base,
                      cadence_uart_state& state, char& out, std::uint64_t timeout_us = 1000000U,
                      std::uint32_t max_polls = k_cadence_default_max_polls) noexcept
{
    if (state.rx_irq_enabled)
    {
        std::uint8_t b = 0U;
        const std::uint64_t start = clock.now_us();
        for (std::uint32_t i = 0U; i < max_polls; ++i)
        {
            if (state.rx_ring.try_pop(b))
            {
                out = static_cast<char>(b);
                return hal::error::k_ok;
            }
            if (timeout_us > 0U && (clock.now_us() - start) >= timeout_us)
            {
                return hal::error::k_timed_out;
            }
        }
        return hal::error::k_timed_out;
    }

    const std::int32_t rc =
        cadence_wait_sr_clear(bus, base, k_cadence_sr_rx_empty, clock, timeout_us, max_polls);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    out = static_cast<char>(bus.read32(base, k_cadence_uart_fifo) & 0xFFU);
    return bus.had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

[[nodiscard]] inline bool cadence_uart_try_get_char(core::mmio_bus& bus, std::uintptr_t base,
                                                    cadence_uart_state& state, char* out) noexcept
{
    if (out == nullptr)
    {
        return false;
    }
    if (state.rx_irq_enabled)
    {
        std::uint8_t b = 0U;
        if (!state.rx_ring.try_pop(b))
        {
            return false;
        }
        *out = static_cast<char>(b);
        return true;
    }

    if ((bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_rx_empty) != 0U)
    {
        return false;
    }
    *out = static_cast<char>(bus.read32(base, k_cadence_uart_fifo) & 0xFFU);
    return !bus.had_bus_fault();
}

inline void cadence_uart_rx_interrupt_enable(core::mmio_bus& bus, core::irq_guard_policy& irq_guard,
                                             core::irq_controller& irqs, std::uintptr_t base,
                                             std::uint32_t gic_id, cadence_uart_state& state,
                                             hal::uart_rx_notify_fn notify_fn, void* arg) noexcept
{
    const core::irq_lock_guard lock(irq_guard);
    state.rx_ring.reset();
    state.notify_fn = notify_fn;
    state.notify_arg = arg;
    state.rx_irq_enabled = true;

    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_rx_empty) != 0U)
        {
            break;
        }
        [[maybe_unused]] const std::uint32_t discard = bus.read32(base, k_cadence_uart_fifo);
    }
    bus.write32(base, k_cadence_uart_rx_wm, 1U);
    bus.write32(base, k_cadence_uart_isr,
                k_cadence_isr_rx_trig | k_cadence_isr_timeout | k_cadence_isr_rovr);
    bus.write32(base, k_cadence_uart_ier, k_cadence_isr_rx_trig | k_cadence_isr_timeout);
    irqs.enable_line(gic_id, 0xA0U);
}

inline void cadence_uart_rx_interrupt_disable(core::mmio_bus& bus,
                                              core::irq_guard_policy& irq_guard,
                                              core::irq_controller& irqs, std::uintptr_t base,
                                              std::uint32_t gic_id,
                                              cadence_uart_state& state) noexcept
{
    const core::irq_lock_guard lock(irq_guard);
    bus.write32(base, k_cadence_uart_idr, k_cadence_isr_rx_trig | k_cadence_isr_timeout);
    state.rx_irq_enabled = false;
    state.notify_fn = nullptr;
    state.notify_arg = nullptr;
    if (state.tx_ring.empty())
    {
        irqs.disable_line(gic_id);
        state.tx_gic_armed = false;
    }
}

[[nodiscard]] inline bool cadence_uart_handle_irq(core::mmio_bus& bus, core::irq_controller& irqs,
                                                  std::uintptr_t base, std::uint32_t gic_id,
                                                  cadence_uart_state& state) noexcept
{
    const std::uint32_t isr = bus.read32(base, k_cadence_uart_isr);
    std::uint32_t clear = 0U;
    if ((isr & k_cadence_isr_tx_empty) != 0U)
    {
        cadence_pump_tx_locked(bus, irqs, base, gic_id, state);
        clear |= k_cadence_isr_tx_empty;
    }
    if ((isr & k_cadence_isr_rovr) != 0U)
    {
        ++state.rx_overrun_count;
        clear |= k_cadence_isr_rovr;
    }

    if (!state.rx_irq_enabled && clear == 0U)
    {
        if (state.tx_gic_armed)
        {
            cadence_pump_tx_locked(bus, irqs, base, gic_id, state);
            bus.write32(base, k_cadence_uart_isr, k_cadence_isr_tx_empty);
            return true;
        }
        return false;
    }

    if (!state.rx_irq_enabled)
    {
        bus.write32(base, k_cadence_uart_isr, clear);
        return true;
    }

    bus.write32(base, k_cadence_uart_isr, isr);

    bool got = false;
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        if ((bus.read32(base, k_cadence_uart_sr) & k_cadence_sr_rx_empty) != 0U)
        {
            break;
        }
        const std::uint8_t byte = static_cast<std::uint8_t>(bus.read32(base, k_cadence_uart_fifo));
        if (state.rx_ring.try_push(byte))
        {
            got = true;
        }
    }

    if (got && state.notify_fn != nullptr)
    {
        state.notify_fn(state.notify_arg);
    }
    return true;
}

} // namespace hephaestus::drivers::detail
