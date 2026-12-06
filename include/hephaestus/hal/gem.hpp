// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gem.hpp
/// @brief Gigabit Ethernet MAC (UG585 Chapter 16).

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Link up or link down.
// ── types ────────────────────────────────────────────────────
enum class gem_link_event : std::uint8_t
{
    down = 0,
    up = 1
};

/// @brief App handlers should be named for the event, e.g. on_link_change.
using gem_link_change_fn = void (*)(gem_link_event ev, void* arg);

/// @brief Initialize gem.
/// @param instance Controller instance.
/// @return k_ok on success, or a negative error code.
// ── init ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t gem_init(std::uint8_t instance);
/// @brief PHY MDIO address discovered by gem_init (0xFF if none found).
/// @return The PHY address.
[[nodiscard]] std::uint8_t gem_phy_addr();
/// @brief Read gem phy.
/// @param phy_addr PHY address.
/// @param reg PHY register.
/// @param val Register value.
/// @return k_ok on success, or a negative error code.
// ── phy ──────────────────────────────────────────────────────
[[nodiscard]] std::int32_t gem_phy_read(std::uint8_t phy_addr, std::uint8_t reg,
                                        std::uint16_t* val);
/// @brief Write gem phy.
/// @param phy_addr PHY address.
/// @param reg PHY register.
/// @param val Register value.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t gem_phy_write(std::uint8_t phy_addr, std::uint8_t reg,
                                         std::uint16_t val);
/// @brief Report whether the link is up.
/// @param instance Controller instance.
/// @return True when the link is up.
// ── link ─────────────────────────────────────────────────────
[[nodiscard]] bool gem_link_up(std::uint8_t instance);

/// @brief Copies the programmed unicast MAC (6 octets).
/// @param out Result written on success.
void gem_get_mac(std::uint8_t out[6]);

/// @brief Required cadence for gem_link_poll() (matches historical Tim6 ~50 ms).
inline constexpr std::uint32_t k_gem_link_poll_period_ms = 50u;

/// @brief Arm PHY/GEM link IRQ bits and register the edge callback.
/// Does not own a timer — the env must call gem_link_poll() about every
/// k_gem_link_poll_period_ms (debounce needs two agreeing polls).
/// @param on_link_change Called when the link state changes.
/// @param arg Value passed to the callback.
void gem_link_interrupt_enable(gem_link_change_fn on_link_change, void* arg);
/// @brief Disable gem link interrupt and clear the callback.
void gem_link_interrupt_disable();

/// @brief One link-watch sample (BMSR + debounce). Call ~every 50 ms.
void gem_link_poll();

/// @brief Monotonic count of gem_link_poll invocations (for IRQ-live smoke).
/// @return The time value.
[[nodiscard]] std::uint32_t gem_link_watch_ticks();

/// @brief Report whether the GEM owns this interrupt.
/// @param gic_id GIC interrupt id.
/// @return True when this driver owns the interrupt.
// ── isr ──────────────────────────────────────────────────────
[[nodiscard]] bool gem_irq_handler_by_gic_id(std::uint32_t gic_id);

/// @brief Ethernet frame TX/RX (DMA descriptors). len includes Ethernet header; FCS is appended by
/// hardware on TX and stripped on RX when configured.
/// @param instance Controller instance.
/// @param frame Ethernet frame bytes.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
// ── frames ───────────────────────────────────────────────────
[[nodiscard]] std::int32_t gem_send_raw(std::uint8_t instance, const void* frame,
                                        std::uint32_t len);
/// @brief Receive one Ethernet frame.
/// @param instance Controller instance.
/// @param frame Ethernet frame bytes.
/// @param max_len Buffer capacity in bytes.
/// @param out_len Number of bytes written.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t gem_recv_raw(std::uint8_t instance, void* frame, std::uint32_t max_len,
                                        std::uint32_t* out_len);

/// @brief Debug snapshot of RX ring / MAC counters (for UART probes).
struct gem_rx_probe
{
    std::uint32_t rx_qbar;
    std::uint32_t rx_status;
    std::uint32_t rx_status_seen;     ///< Sticky OR of RXSR (UG585 XEMACPS_RXSR).
    std::uint32_t rx_resource_errors; ///< UG585 XEMACPS_RXRESERRCNT (frames dropped: no BD).
    std::uint32_t rx_buf_na_hits;     ///< Times RXSR.buffer_not_available was observed.
    std::uint32_t rx_overrun_hits;    ///< Times RXSR.receive_overrun was observed.
    std::uint32_t frames_rx;
    std::uint32_t frames_tx;
    std::uint32_t broadcast_rx;
    std::uint32_t gem_clk_ctrl;
    std::uint32_t rx_head;
    std::uint32_t own_mask; ///< OWN bits for first 32 BDs.
    std::uint32_t ring_size;
    std::uint32_t desc_base;
    std::uint32_t recv_ok;
    std::uint32_t recv_again;
    std::uint32_t desc_addr[8]; ///< First 8 BDs only (UART).
    std::uint32_t desc_status[8];
};

/// @brief Read the GEM receive probe counter.
/// @param out Result written on success.
void read_gem_rx_probe(gem_rx_probe* out);
} // namespace hal
} // namespace hephaestus
