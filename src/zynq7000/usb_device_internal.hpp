// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_device_internal.hpp
/// @brief Zynq USB device queue heads and transfers (UG585 Chapter 15).

// Zynq-7000 PS USB1 ChipIdea device controller: private register map and dQH/dTD
// transfer primitives shared by usb.cpp, usb_ep0.cpp and usb_bulk.cpp.
//
// This header is NOT part of the public HAL API (it lives next to the sources, not in
// hal/inc). The primitives are implemented in usb.cpp because the HAL CMake source list
// is common to every chip directory and a new per-chip .cpp cannot be added to it.
//
// Reference: UG585 Ch. 15, ChipIdea CI13xxx device controller (xusbps_hw.h offsets).
//
// Thread safety: polling-only. All functions must be called from one context (service
// thread or bootloader loop). No IRQ handler touches this state.

#include "hephaestus/hal/clock_us.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
// ── registers ────────────────────────────────────────────────
namespace zynqusb
{
/// @brief Default is USB1. usb_device_select_controller(0) points this at USB0 (ZedBoard OTG,
/// 0xE0002000). UG585 Ch. 15: both cores share the map.
/// @return The register base of the USB device.
[[nodiscard]] std::uint32_t device_base();

/// @brief SLCR (clock / reset gates).
constexpr std::uint32_t k_slcr = 0xF8000000u;
/// @brief Unlock slcr.
constexpr std::uint32_t k_slcr_unlock = 0x008u;
/// @brief Slcr unlock key.
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0Du;
/// @brief Aper clk ctrl.
constexpr std::uint32_t k_aper_clk_ctrl = 0x12Cu;
/// @brief Slcr usb rst ctrl.
constexpr std::uint32_t k_slcr_usb_rst_ctrl = 0x210u;
/// @brief APER_CLK_CTRL: bit 2 USB0, bit 3 USB1. USB_RST_CTRL: bit 0 USB0, bit 1 USB1.
/// @return The clock-control bit for the USB device.
[[nodiscard]] std::uint32_t device_clk_bit();
/// @brief Return the reset bit for this USB device.
/// @return The reset bit for the USB device.
[[nodiscard]] std::uint32_t device_rst_mask();
/// @brief Return the GIC id for this USB device.
/// @return The interrupt id.
[[nodiscard]] std::uint32_t device_gic_id();

/// @brief Operational registers (offsets from kUsbBase).
constexpr std::uint32_t k_cmd = 0x140u;
/// @brief Sts.
constexpr std::uint32_t k_sts = 0x144u;
/// @brief Intr.
constexpr std::uint32_t k_intr = 0x148u;
/// @brief Device addr.
constexpr std::uint32_t k_device_addr = 0x154u;
/// @brief Endpt list addr.
constexpr std::uint32_t k_endpt_list_addr = 0x158u;
/// @brief Ulpi view.
constexpr std::uint32_t k_ulpi_view = 0x170u;
/// @brief Port sc.
constexpr std::uint32_t k_port_sc = 0x184u;
/// @brief Otg sc.
constexpr std::uint32_t k_otg_sc = 0x1A4u;
/// @brief Mode.
constexpr std::uint32_t k_mode = 0x1A8u;
/// @brief Endpt setup stat.
constexpr std::uint32_t k_endpt_setup_stat = 0x1ACu;
/// @brief Endpt prime.
constexpr std::uint32_t k_endpt_prime = 0x1B0u;
/// @brief Flush endpt.
constexpr std::uint32_t k_endpt_flush = 0x1B4u;
/// @brief Endpt stat.
constexpr std::uint32_t k_endpt_stat = 0x1B8u;
/// @brief Endpt complete.
constexpr std::uint32_t k_endpt_complete = 0x1BCu;
/// @brief + 4 * endpoint number.
constexpr std::uint32_t k_endpt_ctrl0 = 0x1C0u;

/// @brief USBCMD.
constexpr std::uint32_t k_cmd_rs = 1u << 0;
constexpr std::uint32_t k_cmd_rst = 1u << 1;
constexpr std::uint32_t k_cmd_sutw = 1u << 13; // setup tripwire

/// @brief USBSTS / USBINTR (same bit positions).
constexpr std::uint32_t k_sts_ui = 1u << 0;
constexpr std::uint32_t k_sts_uei = 1u << 1;
constexpr std::uint32_t k_sts_pci = 1u << 2;
constexpr std::uint32_t k_sts_sei = 1u << 4;
constexpr std::uint32_t k_sts_uri = 1u << 6;
constexpr std::uint32_t k_sts_sri = 1u << 7;
constexpr std::uint32_t k_sts_sli = 1u << 8;

/// @brief USBMODE.
constexpr std::uint32_t k_mode_cm_mask = 0x3u;
/// @brief Mode cm device.
constexpr std::uint32_t k_mode_cm_device = 0x2u;
/// @brief setup lockout off (use tripwire).
constexpr std::uint32_t k_mode_slom = 1u << 3; // setup lockout off (use tripwire)

/// @brief PORTSC.
constexpr std::uint32_t k_port_susp = 1u << 7;
constexpr std::uint32_t k_port_pr = 1u << 8;
constexpr std::uint32_t k_port_pspd_shift = 26u;
constexpr std::uint32_t k_port_pspd_mask = 3u << k_port_pspd_shift;

/// @brief OTGSC B-session valid (VBUS present).
constexpr std::uint32_t k_otgsc_bsv = 1u << 11; // B-session valid (VBUS present)

/// @brief DEVICEADDR.
constexpr std::uint32_t k_dev_addr_shift = 25u;
/// @brief advance: latch after IN status.
constexpr std::uint32_t k_dev_addr_usb_adra = 1u << 24; // advance: latch after IN status

/// @brief ULPI viewport.
constexpr std::uint32_t k_ulpi_run = 1u << 30;
constexpr std::uint32_t k_ulpi_wake = 1u << 31;
constexpr std::uint32_t k_ulpi_rw = 1u << 29;

/// @brief ENDPTCTRLn.
constexpr std::uint32_t k_ctrl_rx_stall = 1u << 0;
constexpr std::uint32_t k_ctrl_rx_type_shift = 2u;
constexpr std::uint32_t k_ctrl_rx_toggle_reset = 1u << 6;
constexpr std::uint32_t k_ctrl_rx_enable = 1u << 7;
constexpr std::uint32_t k_ctrl_tx_stall = 1u << 16;
constexpr std::uint32_t k_ctrl_tx_type_shift = 18u;
constexpr std::uint32_t k_ctrl_tx_toggle_reset = 1u << 22;
constexpr std::uint32_t k_ctrl_tx_enable = 1u << 23;
constexpr std::uint32_t k_ep_type_control = 0u;
constexpr std::uint32_t k_ep_type_bulk = 2u;

/// @brief Endpoint bit masks for ENDPTPRIME / FLUSH / STAT / COMPLETE. EP0 and EP1 (matches the
/// descriptors).
constexpr std::uint32_t k_ep_count = 2;
/// @brief Max packet.
constexpr std::uint16_t k_max_packet = 64;

/// @brief Return the endpoint bit mask.
/// @param ep Endpoint number.
/// @param in True for an IN endpoint.
/// @return The endpoint bit mask.
inline std::uint32_t ep_mask(std::uint8_t ep, bool in)
{
    return in ? (1u << (16u + ep)) : (1u << ep);
}

/// @brief Return a USB register.
/// @param off Register offset.
/// @return A reference to the object.
inline volatile std::uint32_t& reg(std::uint32_t off)
{
    return *reinterpret_cast<volatile std::uint32_t*>(device_base() + off);
}

/// @brief Return an SLCR register.
/// @param off Register offset.
/// @return A reference to the object.
inline volatile std::uint32_t& slcr_reg(std::uint32_t off)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_slcr + off);
}

/// @brief Spin with a clock_us budget and an iteration fallback (clock_us may be 0 early).
/// @param pred Predicate.
/// @param timeout_ms Timeout in milliseconds.
/// @return True when the predicate holds before the timeout.
template <typename Pred>
[[nodiscard]] bool spin_until(Pred pred, std::uint32_t timeout_ms)
{
    const std::uint32_t t0 = ::hephaestus::hal::clock_us();
    const std::uint32_t budget_us = timeout_ms * 1000u;
    std::uint32_t spins = timeout_ms * 20000u + 1u;
    while (spins != 0u)
    {
        if (pred())
        {
            return true;
        }
        if (t0 != 0u && (::hephaestus::hal::clock_us() - t0) > budget_us)
        {
            return false;
        }
        --spins;
    }
    return false;
}

/// @brief Idle, active, done, or error.
enum class xfer_state : std::uint8_t
{
    // nothing submitted
    idle,   // nothing submitted
    active, // submitted, host has not completed it yet
    done,   // completed OK (actual byte count valid)
    error,  // halted / data-buffer / transaction error
};

/// @brief 64-byte device queue head (ChipIdea dQH). Table base must be 2 KB aligned.
struct alignas(64) dqh
{
    std::uint32_t cap;
    std::uint32_t cur_dtd;
    std::uint32_t next_dtd;
    std::uint32_t token;
    std::uint32_t buffer[5];
    std::uint32_t reserved;
    std::uint32_t setup[2];
    std::uint32_t pad[4];
};

/// @brief 32-byte device transfer descriptor (ChipIdea dTD).
struct alignas(32) dtd
{
    std::uint32_t next;
    std::uint32_t token;
    std::uint32_t buffer[5];
    std::uint32_t pad;
};

/// @brief Static assert.
static_assert(sizeof(dqh) == 64, "dQH must be 64 bytes");
/// @brief Static assert.
static_assert(sizeof(dtd) == 32, "dTD must be 32 bytes");

/// @brief Clean / invalidate D-cache ranges (Cortex-A9 L1, same approach as usb_host.cpp).
/// @param addr Address of the range to maintain.
/// @param size Number of bytes.
void cache_clean(const void* addr, std::uint32_t size);
/// @brief Invalidate the data cache for a buffer.
/// @param addr Address of the range to maintain.
/// @param size Number of bytes.
void cache_invalidate(const void* addr, std::uint32_t size);

/// @brief Zero the QH table / dTDs / buffers and program the EP0 and EP1 QH capabilities.
void core_reset_queues();

/// @brief Cancel every in-flight transfer and flush all endpoints (bus reset path).
void core_flush_all();

/// @brief Submit one transfer. IN: copies len bytes (<= k_max_packet) from data into an internal
/// cache-line-aligned buffer. OUT: len is the receive capacity. Returns k_busy if the endpoint
/// already has a transfer in flight.
/// @param ep Endpoint number.
/// @param in True for an IN endpoint.
/// @param data Bytes to read or write.
/// @param len Number of bytes.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t xfer_start(std::uint8_t ep, bool in, const std::uint8_t* data,
                                      std::uint16_t len);

/// @brief Reap a submitted transfer. Done/Error are returned once, then the slot is Idle.
/// @param ep Endpoint number.
/// @param in True for an IN endpoint.
/// @param actual Number of bytes transferred.
/// @return The transfer state.
xfer_state xfer_poll(std::uint8_t ep, bool in, std::uint16_t* actual);

/// @brief Report whether a transfer is still active.
/// @param ep Endpoint number.
/// @param in True for an IN endpoint.
/// @return True when a transfer is pending.
[[nodiscard]] bool xfer_pending(std::uint8_t ep, bool in);

/// @brief Flush an endpoint and drop any in-flight transfer without reporting it.
/// @param ep Endpoint number.
/// @param in True for an IN endpoint.
void xfer_cancel(std::uint8_t ep, bool in);

/// @brief Receive buffer of an OUT endpoint (valid after xfer_poll returned Done).
/// @param ep Endpoint number.
/// @return The received bytes.
const std::uint8_t* rx_buffer(std::uint8_t ep);

/// @brief Read the 8-byte SETUP packet using the setup tripwire protocol. Returns false if no SETUP
/// is pending on EP0.
/// @param out Result written on success.
/// @return True when a setup packet was read.
[[nodiscard]] bool read_setup_packet(std::uint8_t out[8]);

/// @brief True when VBUS is valid at the PHY (OTGSC.BSV).
/// @return True when VBUS is present.
[[nodiscard]] bool vbus_present();

} // namespace zynqusb
} // namespace hal
} // namespace hephaestus
