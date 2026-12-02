// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB1 device controller (ChipIdea CI13xxx, ULPI PHY), polling-only.
// Register-level; no Xilinx usbps library. Phase 45.
// Reference: UG585 Ch. 15, xusbps_hw.h offsets, hal/src/zynq7000/usb_host.cpp (clock,
// ULPI viewport and cache-maintenance patterns).
//
// This file owns the controller lifecycle (init/start/stop), bus events, the shared
// dQH/dTD transfer primitives declared in usb_device_internal.hpp, and SETUP dispatch to
// usb_ep0.cpp. Bulk endpoint state lives in usb_bulk.cpp.

#include "hephaestus/hal/usb.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "usb_device_internal.hpp"

#include <cstring>

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace zynqusb
{
// USB1 until usb_device_select_controller(0). UG585 APER bit 2/3, USB_RST bit 0/1,
// GIC IDs 53 and 76.
std::uint32_t g_usb_base = 0xE0003000u;
std::uint32_t g_usb_clk_bit = 3u;
std::uint32_t g_usb_rst_mask = 1u << 1;
std::uint32_t g_usb_gic = 76u;
std::uint8_t g_last_setup[8] = {};
std::uint32_t g_setup_count = 0;

std::uint32_t device_base()
{
    return g_usb_base;
}

std::uint32_t device_clk_bit()
{
    return g_usb_clk_bit;
}

std::uint32_t device_rst_mask()
{
    return g_usb_rst_mask;
}

std::uint32_t device_gic_id()
{
    return g_usb_gic;
}

namespace
{
constexpr std::uint32_t k_qh_count = k_ep_count * 2u; // [ep * 2 + (in ? 1 : 0)]
constexpr std::uint32_t k_qh_cap_mpl_shift = 16u;
constexpr std::uint32_t k_qh_cap_ios = 1u << 15;
constexpr std::uint32_t k_dtd_terminate = 1u;
constexpr std::uint32_t k_dtd_active = 1u << 7;
constexpr std::uint32_t k_dtd_halted = 1u << 6;
constexpr std::uint32_t k_dtd_buf_err = 1u << 5;
constexpr std::uint32_t k_dtd_xact_err = 1u << 3;
constexpr std::uint32_t k_dtd_ioc = 1u << 15;
constexpr std::uint32_t k_dtd_err_mask = k_dtd_halted | k_dtd_buf_err | k_dtd_xact_err;
constexpr std::uint32_t k_dtd_len_shift = 16u;
constexpr std::uint32_t k_dtd_len_mask = 0x7FFFu;

// QH table must be 2 KB aligned (ENDPTLISTADDR[10:0] are reserved).
alignas(2048) dqh qh_table[k_qh_count];
dtd s_dtd[k_qh_count];
alignas(64) std::uint8_t ep_buf[k_qh_count][k_max_packet];
bool s_pending[k_qh_count] = {};
std::uint16_t s_req_len[k_qh_count] = {};

std::uint32_t qh_index(std::uint8_t ep, bool in)
{
    return static_cast<std::uint32_t>(ep) * 2u + (in ? 1u : 0u);
}

void compiler_barrier()
{
    __asm volatile("" ::: "memory");
}
} // namespace

void cache_clean(const void* addr, std::uint32_t size)
{
    std::uintptr_t start = reinterpret_cast<std::uintptr_t>(addr) & ~std::uintptr_t{31};
    const std::uintptr_t end = reinterpret_cast<std::uintptr_t>(addr) + size;
    for (std::uintptr_t p = start; p < end; p += 32)
    {
        __asm volatile("mcr p15, 0, %0, c7, c10, 1" ::"r"(p) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void cache_invalidate(const void* addr, std::uint32_t size)
{
    std::uintptr_t start = reinterpret_cast<std::uintptr_t>(addr) & ~std::uintptr_t{31};
    const std::uintptr_t end = reinterpret_cast<std::uintptr_t>(addr) + size;
    for (std::uintptr_t p = start; p < end; p += 32)
    {
        __asm volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(p) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void core_reset_queues()
{
    std::memset(qh_table, 0, sizeof(qh_table));
    std::memset(s_dtd, 0, sizeof(s_dtd));
    std::memset(ep_buf, 0, sizeof(ep_buf));
    for (std::uint32_t i = 0; i < k_qh_count; ++i)
    {
        s_pending[i] = false;
        s_req_len[i] = 0;
        qh_table[i].next_dtd = k_dtd_terminate;
        qh_table[i].cap = static_cast<std::uint32_t>(k_max_packet) << k_qh_cap_mpl_shift;
    }
    // EP0 OUT: interrupt on SETUP so ENDPTSETUPSTAT latches.
    qh_table[qh_index(0, false)].cap |= k_qh_cap_ios;
    cache_clean(qh_table, sizeof(qh_table));
    cache_clean(s_dtd, sizeof(s_dtd));
    cache_clean(ep_buf, sizeof(ep_buf));
    reg(k_endpt_list_addr) =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&qh_table[0]));
}

void xfer_cancel(std::uint8_t ep, bool in)
{
    if (ep >= k_ep_count)
    {
        return;
    }
    const std::uint32_t idx = qh_index(ep, in);
    const std::uint32_t mask = ep_mask(ep, in);
    if (!s_pending[idx] && (reg(k_endpt_stat) & mask) == 0u)
    {
        return;
    }
    // A flush can race a packet in progress; repeat until the endpoint is idle.
    for (std::uint32_t attempt = 0; attempt < 4u; ++attempt)
    {
        reg(k_endpt_flush) = mask;
        if (!spin_until([mask]() -> bool { return (reg(k_endpt_flush) & mask) == 0u; }, 2))
        {
            // The flush bit stayed set. The next attempt writes it again.
        }
        if ((reg(k_endpt_stat) & mask) == 0u)
        {
            break;
        }
    }
    reg(k_endpt_complete) = mask;
    cache_invalidate(&qh_table[idx], 32);
    qh_table[idx].next_dtd = k_dtd_terminate;
    qh_table[idx].token = 0;
    cache_clean(&qh_table[idx], 32);
    s_pending[idx] = false;
}

void core_flush_all()
{
    for (std::uint8_t ep = 0; ep < k_ep_count; ++ep)
    {
        xfer_cancel(ep, false);
        xfer_cancel(ep, true);
    }
    reg(k_endpt_setup_stat) = reg(k_endpt_setup_stat);
    reg(k_endpt_complete) = 0xFFFFFFFFu;
}

std::int32_t xfer_start(std::uint8_t ep, bool in, const std::uint8_t* data, std::uint16_t len)
{
    if (ep >= k_ep_count || len > k_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (in && len > 0u && data == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint32_t idx = qh_index(ep, in);
    if (s_pending[idx])
    {
        return ::hephaestus::hal::error::k_busy;
    }

    std::uint8_t* buf = ep_buf[idx];
    if (in)
    {
        if (len > 0u)
        {
            std::memcpy(buf, data, len);
        }
        cache_clean(buf, k_max_packet);
    }
    else
    {
        // Drop stale lines so a later write-back cannot overwrite DMA data.
        cache_invalidate(buf, k_max_packet);
    }

    dtd& td = s_dtd[idx];
    const std::uintptr_t pa = reinterpret_cast<std::uintptr_t>(buf);
    td.next = k_dtd_terminate;
    td.token = (static_cast<std::uint32_t>(len) << k_dtd_len_shift) | k_dtd_ioc | k_dtd_active;
    td.buffer[0] = static_cast<std::uint32_t>(pa);
    for (std::uint32_t i = 1; i < 5u; ++i)
    {
        td.buffer[i] = static_cast<std::uint32_t>((pa & ~std::uintptr_t{0xFFFu}) + i * 0x1000u);
    }
    cache_clean(&td, sizeof(td));

    // Only words 0..7 (first cache line) are CPU-written; the setup bytes in the
    // second line are hardware-written and must never be dirtied by us.
    cache_invalidate(&qh_table[idx], 32);
    qh_table[idx].next_dtd = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&td));
    qh_table[idx].token = 0;
    cache_clean(&qh_table[idx], 32);

    s_pending[idx] = true;
    s_req_len[idx] = len;
    reg(k_endpt_prime) = ep_mask(ep, in);
    const std::uint32_t mask = ep_mask(ep, in);
    if (!spin_until([mask]() -> bool { return (reg(k_endpt_prime) & mask) == 0u; }, 2))
    {
        // Prime did not clear in the budget. The transfer stays pending.
    }
    return ::hephaestus::hal::error::k_ok;
}

xfer_state xfer_poll(std::uint8_t ep, bool in, std::uint16_t* actual)
{
    if (ep >= k_ep_count)
    {
        return xfer_state::idle;
    }
    const std::uint32_t idx = qh_index(ep, in);
    if (!s_pending[idx])
    {
        return xfer_state::idle;
    }

    dtd& td = s_dtd[idx];
    cache_invalidate(&td, sizeof(td));
    compiler_barrier();
    const std::uint32_t token = td.token;
    if ((token & k_dtd_active) != 0u && (token & k_dtd_err_mask) == 0u)
    {
        return xfer_state::active;
    }

    const std::uint32_t mask = ep_mask(ep, in);
    reg(k_endpt_complete) = mask;
    s_pending[idx] = false;

    if ((token & k_dtd_err_mask) != 0u)
    {
        xfer_cancel(ep, in);
        return xfer_state::error;
    }

    if (actual != nullptr)
    {
        const std::uint32_t remaining = (token >> k_dtd_len_shift) & k_dtd_len_mask;
        *actual = static_cast<std::uint16_t>(s_req_len[idx] > remaining ? s_req_len[idx] - remaining
                                                                        : 0u);
    }
    if (!in)
    {
        cache_invalidate(ep_buf[idx], k_max_packet);
    }
    return xfer_state::done;
}

bool xfer_pending(std::uint8_t ep, bool in)
{
    return ep < k_ep_count && s_pending[qh_index(ep, in)];
}

const std::uint8_t* rx_buffer(std::uint8_t ep)
{
    return ep < k_ep_count ? ep_buf[qh_index(ep, false)] : nullptr;
}

bool read_setup_packet(std::uint8_t out[8])
{
    if ((reg(k_endpt_setup_stat) & 1u) == 0u)
    {
        return false;
    }
    // Tripwire first, then clear ENDPTSETUPSTAT. Clearing first drops a
    // SETUP that arrives while the queue head is being read.
    const dqh& qh0 = qh_table[qh_index(0, false)];
    std::uint32_t words[2] = {};
    std::uint32_t guard = 0;
    do
    {
        reg(k_cmd) |= k_cmd_sutw;
        cache_invalidate(&qh0, sizeof(qh0));
        compiler_barrier();
        words[0] = qh0.setup[0];
        words[1] = qh0.setup[1];
        ++guard;
    } while ((reg(k_cmd) & k_cmd_sutw) == 0u && guard < 16u);
    reg(k_endpt_setup_stat) = 1u;
    reg(k_cmd) &= ~k_cmd_sutw;
    std::memcpy(out, words, 8);
    std::memcpy(g_last_setup, words, 8);
    ++g_setup_count;
    return true;
}

bool vbus_present()
{
    return (reg(k_otg_sc) & k_otgsc_bsv) != 0u;
}
} // namespace zynqusb
} // namespace hal
} // namespace hephaestus

namespace
{
using namespace hephaestus::hal::zynqusb;

constexpr std::uint32_t k_event_reset = 1u << 0;
constexpr std::uint32_t k_event_enumerated = 1u << 1;
constexpr std::uint32_t k_event_suspend = 1u << 2;
constexpr std::uint32_t k_event_resume = 1u << 3;
constexpr std::uint32_t k_event_sof = 1u << 4;

// USB1 GIC ID 76 until usb_device_select_controller chooses USB0 (ID 53).

bool s_initialized = false;
bool s_started = false;
bool s_enumerated = false;
bool s_resetting = false;
bool s_suspended = false;
bool s_sof_enabled = false;
bool s_irq_armed = false;
std::uint32_t s_pending_events = 0;

bool ulpi_wait(std::uint32_t bit)
{
    return spin_until([bit]() -> bool { return (reg(k_ulpi_view) & bit) == 0u; }, 20);
}

// UG585 PORTSC1.PHCD: with USBCMD.RS clear, the controller may stop the
// ULPI clock. Further viewport ops then time out and look like a dead PHY.
void release_phy_clock()
{
    if (device_base() != 0xE0002000u)
    {
        return;
    }
    std::uint32_t port = reg(k_port_sc);
    port &= ~((1u << 1) | (1u << 3) | (1u << 5) | (1u << 8) | (1u << 23) | (1u << 25) | (1u << 30));
    port |= (1u << 31) | (1u << 24);
    reg(k_port_sc) = port;
}

void pulse_slcr_usb_reset();

bool ulpi_idle()
{
    release_phy_clock();
    if (ulpi_wait(k_ulpi_run) && ulpi_wait(k_ulpi_wake))
    {
        return true;
    }
    // A timed-out RUN bit stays set across USBCMD.RST. The SLCR reset
    // clears it. One try only, so a dead PHY cannot spin here.
    pulse_slcr_usb_reset();
    reg(k_mode) = k_mode_cm_device | k_mode_slom;
    release_phy_clock();
    return ulpi_wait(k_ulpi_run) && ulpi_wait(k_ulpi_wake);
}

bool ulpi_write(std::uint8_t addr, std::uint8_t value)
{
    if (!ulpi_idle())
    {
        return false;
    }
    reg(k_ulpi_view) = k_ulpi_wake;
    if (!ulpi_wait(k_ulpi_wake))
    {
        return false;
    }
    reg(k_ulpi_view) = (static_cast<std::uint32_t>(addr) << 16) | k_ulpi_rw | k_ulpi_run |
                       static_cast<std::uint32_t>(value);
    if (ulpi_wait(k_ulpi_run))
    {
        return true;
    }
    pulse_slcr_usb_reset();
    reg(k_mode) = k_mode_cm_device | k_mode_slom;
    return false;
}

bool ulpi_read(std::uint8_t addr, std::uint8_t* value)
{
    if (!ulpi_idle())
    {
        return false;
    }
    reg(k_ulpi_view) = k_ulpi_wake;
    if (!ulpi_wait(k_ulpi_wake))
    {
        return false;
    }
    reg(k_ulpi_view) = (static_cast<std::uint32_t>(addr) << 16) | k_ulpi_run;
    if (!ulpi_wait(k_ulpi_run))
    {
        return false;
    }
    *value = static_cast<std::uint8_t>((reg(k_ulpi_view) >> 8) & 0xFFu);
    return true;
}

void pulse_slcr_usb_reset();

// Best effort: a PHY that does not answer is not fatal (clock may start on RS).
void configure_phy_for_device()
{
    if (device_base() == 0xE0002000u)
    {
        // The TUSB1210 reset is a power-on circuit. Give it time to
        // answer, and do not write Function Control until it does.
        // Vendor id low byte 0x51 is the TI id in ULPI reg 0.
        bool awake = false;
        for (std::uint32_t attempt = 0; attempt < 8u && !awake; ++attempt)
        {
            std::uint8_t id0 = 0;
            if (ulpi_read(0x00, &id0) && id0 == 0x51u)
            {
                awake = true;
                break;
            }
            pulse_slcr_usb_reset();
        }
        if (!awake)
        {
            reg(k_mode) = k_mode_cm_device | k_mode_slom;
            return;
        }
        // Function Control clear (0x06) drops XcvrSelect, TermSelect and
        // OpMode. A direct write of 0x40 did not stick (read back 0x55).
        // SuspendM is set afterwards so the PHY clock stays on.
        for (std::uint32_t attempt = 0; attempt < 4u; ++attempt)
        {
            if (!ulpi_write(0x06, 0x1Fu) || !ulpi_write(0x05, 1u << 6))
            {
                continue;
            }
            std::uint8_t fn = 0xFF;
            if (ulpi_read(0x04, &fn) && fn == 0x40u)
            {
                break;
            }
        }
        // A direct write of OTG Control does not stick (read back 0xCA,
        // DpPulldown still on). Clear then set. IdPullup first, then
        // the D+/D- pulldowns. No D+ pull-up yet.
        if (!ulpi_write(0x0C, 0xFEu) || !ulpi_write(0x0B, 0x01u) || !ulpi_write(0x0B, 0x06u))
        {
            // The PHY did not take the OTG control update. Device mode is still requested.
        }
        reg(k_mode) = k_mode_cm_device | k_mode_slom;
        return;
    }
    // USB3320 OTG Control clear register (0x0C): drop D+/D- pulldowns, VBUS charge and
    // drive so the PHY presents a B-device (bits 1..6).
    // Function Control set register (0x05): SuspendM (bit 6) keeps the PHY clock alive.
    if (!ulpi_write(0x0C, 0x7E) || !ulpi_write(0x05, 1u << 6))
    {
        // The USB3320 did not accept the B-device setup. Run can still start the clock.
    }
}

// USBCMD.RST leaves a stuck ULPI viewport RUN bit set. The SLCR USB
// reset clears it. Seen on Zed USB0: viewport stayed 0x6806511F across
// USBCMD.RST and read 0x08005100 (TI vendor byte) after this pulse.
void pulse_slcr_usb_reset()
{
    slcr_reg(k_slcr_unlock) = k_slcr_unlock_key;
    slcr_reg(k_slcr_usb_rst_ctrl) |= device_rst_mask();
    if (spin_until([]() -> bool { return false; }, 2))
    {
        // The predicate is constantly false. The call is only a reset pulse.
    }
    slcr_reg(k_slcr_usb_rst_ctrl) &= ~device_rst_mask();
    if (spin_until([]() -> bool { return false; }, 2))
    {
        // The predicate is constantly false. The call is only a reset pulse.
    }
}

void enable_device_clock()
{
    slcr_reg(k_slcr_unlock) = k_slcr_unlock_key;
    if (device_base() == 0xE0002000u)
    {
        // UG585 USB0_CLK_CTRL: SRCSEL 6:4 reset is 0x4, so the ULPI clock
        // pin is an input. ZedBoard HW UG 2.3.1: TUSB1210 REFCLK is
        // grounded and the Zynq drives CLOCK. IO PLL is 1000 MHz
        // (FBDIV 30); divisor 17 is about 58.8 MHz, inside 60 MHz +/- 10%.
        constexpr std::uint32_t k_usb0_clk_ctrl = 0x130u;
        std::uint32_t clk = slcr_reg(k_usb0_clk_ctrl);
        clk &= ~((0x3Fu << 8) | (0x7u << 4));
        clk |= (17u << 8) | 1u;
        // Hold the controller in reset while the ULPI clock source changes.
        slcr_reg(k_slcr_usb_rst_ctrl) |= device_rst_mask();
        slcr_reg(k_usb0_clk_ctrl) = clk;
    }
    slcr_reg(k_aper_clk_ctrl) |= (1u << device_clk_bit());
    slcr_reg(k_slcr_usb_rst_ctrl) &= ~device_rst_mask();
}

std::int32_t controller_reset()
{
    reg(k_cmd) &= ~k_cmd_rs;
    reg(k_cmd) |= k_cmd_rst;
    if (!spin_until([]() -> bool { return (reg(k_cmd) & k_cmd_rst) == 0u; }, 100))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

void handle_bus_reset()
{
    s_enumerated = false;
    s_suspended = false;
    reg(k_endpt_setup_stat) = reg(k_endpt_setup_stat);
    reg(k_endpt_complete) = 0xFFFFFFFFu;
    reg(k_device_addr) = 0;
    core_flush_all();
    if (::hephaestus::hal::usb_bulk_deinit(1) != ::hephaestus::hal::error::k_ok)
    {
        // Bulk did not stop. EP0 is still restarted for the bus reset.
    }
    ::hephaestus::hal::usb_ep0_reset();
    if (::hephaestus::hal::usb_ep0_init() != ::hephaestus::hal::error::k_ok)
    {
        // EP0 did not re-arm. The address is already cleared.
    }
}

::hephaestus::hal::setup_packet parse_setup(const std::uint8_t raw[8])
{
    ::hephaestus::hal::setup_packet sp{};
    sp.bm_request_type = raw[0];
    sp.b_request = raw[1];
    sp.w_value = static_cast<std::uint16_t>(raw[2] | (raw[3] << 8));
    sp.w_index = static_cast<std::uint16_t>(raw[4] | (raw[5] << 8));
    sp.w_length = static_cast<std::uint16_t>(raw[6] | (raw[7] << 8));
    return sp;
}

std::uint32_t take_pending_event()
{
    static constexpr std::uint32_t k_order[] = {k_event_reset, k_event_enumerated, k_event_suspend,
                                                k_event_resume, k_event_sof};
    for (std::uint32_t bit : k_order)
    {
        if ((s_pending_events & bit) != 0u)
        {
            s_pending_events &= ~bit;
            return bit;
        }
    }
    return 0;
}

void latch_hardware_events()
{
    const std::uint32_t sts = reg(k_sts);
    if (sts == 0u)
    {
        return;
    }
    // Transfer-complete bits are reaped from the dTDs; just acknowledge them here.
    reg(k_sts) = sts & (k_sts_ui | k_sts_uei | k_sts_sei);

    if ((sts & k_sts_uri) != 0u)
    {
        reg(k_sts) = k_sts_uri;
        handle_bus_reset();
        s_pending_events |= k_event_reset;
        s_resetting = true;
    }
    if (s_resetting && (reg(k_port_sc) & k_port_pr) == 0u)
    {
        // Zynq has no separate speed-enumeration-done interrupt: the host's reset
        // (and HS chirp) is complete once PORTSC.PR drops and PSPD is resolved.
        s_resetting = false;
        s_enumerated = true;
        s_pending_events |= k_event_enumerated;
    }
    if ((sts & k_sts_sli) != 0u)
    {
        reg(k_sts) = k_sts_sli;
        s_suspended = true;
        s_pending_events |= k_event_suspend;
    }
    if ((sts & k_sts_pci) != 0u)
    {
        reg(k_sts) = k_sts_pci;
        if (s_suspended && (reg(k_port_sc) & k_port_susp) == 0u)
        {
            s_suspended = false;
            s_pending_events |= k_event_resume;
        }
    }
    if ((sts & k_sts_sri) != 0u)
    {
        reg(k_sts) = k_sts_sri;
        if (s_sof_enabled)
        {
            s_pending_events |= k_event_sof;
        }
    }
}

bool service_usb_irq()
{
    if (!s_irq_armed || !s_started)
    {
        return false;
    }
    if (reg(k_sts) == 0u)
    {
        return false;
    }
    latch_hardware_events();
    return true;
}

void arm_usb_irq()
{
    s_irq_armed = true;
    // UI / UEI / PCI / URI / SRI / SLI — match ChipIdea common set.
    std::uint32_t intr = k_sts_ui | k_sts_uei | k_sts_pci | k_sts_uri | k_sts_sli;
    if (s_sof_enabled)
    {
        intr |= k_sts_sri;
    }
    reg(k_intr) = intr;
    ::hephaestus::hal::irq_adapter_line_enable(device_gic_id(), 0xA0u);
}

// ULPI OTG Control set register. Bit 0 is IdPullup. OTGSC.IDPU does not
// pull the TUSB1210 ID pin up; without this bit a floating ID reads low
// and the plug looks like a host cable.
void arm_id_pullup()
{
    if (device_base() != 0xE0002000u)
    {
        return;
    }
    release_phy_clock();
    if (!ulpi_write(0x0B, 0x01u))
    {
        // IdPullup was not set. A floating ID pin can still look like a host plug.
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{

// ── probe ────────────────────────────────────────────────────
void usb_device_select_controller(std::uint32_t index)
{
    if (index == 0u)
    {
        zynqusb::g_usb_base = 0xE0002000u;
        zynqusb::g_usb_clk_bit = 2u;
        zynqusb::g_usb_rst_mask = 1u << 0;
        zynqusb::g_usb_gic = 53u;
        return;
    }
    zynqusb::g_usb_base = 0xE0003000u;
    zynqusb::g_usb_clk_bit = 3u;
    zynqusb::g_usb_rst_mask = 1u << 1;
    zynqusb::g_usb_gic = 76u;
}
std::uint32_t usb_device_phy_id()
{
    std::uint8_t id[4] = {};
    for (std::uint8_t i = 0; i < 4u; ++i)
    {
        if (!ulpi_read(i, &id[i]))
        {
            return 0xFFFFFFFFu;
        }
    }
    return (static_cast<std::uint32_t>(id[0]) << 24) | (static_cast<std::uint32_t>(id[1]) << 16) |
           (static_cast<std::uint32_t>(id[2]) << 8) | id[3];
}

std::uint32_t usb_device_otg_status()
{
    return reg(k_otg_sc);
}

void usb_device_arm_id_pullup()
{
    arm_id_pullup();
}

std::uint8_t usb_device_phy_reg(std::uint8_t addr)
{
    std::uint8_t value = 0xFF;
    if (!ulpi_read(addr, &value))
    {
        return 0xFF;
    }
    return value;
}

std::uint32_t usb_device_last_setup(std::uint8_t out[8])
{
    if (out != nullptr)
    {
        std::memcpy(out, zynqusb::g_last_setup, 8);
    }
    return zynqusb::g_setup_count;
}

// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_device_init(const usb_device_config& config)
{
    // FIFO word counts are accepted for API parity with the OTG_FS cores; the ChipIdea
    // controller has fixed internal FIFOs, so they are validated but unused.
    if (config.rx_fifo_words == 0 || config.ep0_tx_fifo_words == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    s_initialized = false;
    s_started = false;
    s_enumerated = false;
    s_resetting = false;
    s_suspended = false;
    s_pending_events = 0;
    s_sof_enabled = config.sof_interrupt;

    enable_device_clock();

    std::int32_t st = controller_reset();
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }

    reg(k_mode) = k_mode_cm_device | k_mode_slom;
    if ((reg(k_mode) & k_mode_cm_mask) != k_mode_cm_device)
    {
        return ::hephaestus::hal::error::k_io;
    }

    configure_phy_for_device();

    core_reset_queues();

    reg(k_device_addr) = 0;
    reg(k_sts) = 0xFFFFFFFFu;
    std::uint32_t intr = k_sts_ui | k_sts_uei | k_sts_pci | k_sts_sei | k_sts_uri | k_sts_sli;
    if (config.sof_interrupt)
    {
        intr |= k_sts_sri;
    }
    reg(k_intr) = intr;

    const std::int32_t ep0 = usb_ep0_init();
    if (ep0 != ::hephaestus::hal::error::k_ok)
    {
        return ep0;
    }
    s_initialized = true;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_device_start()
{
    if (!s_initialized)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::int32_t ep0 = usb_ep0_init();
    if (ep0 != ::hephaestus::hal::error::k_ok)
    {
        return ep0;
    }
    if (device_base() == 0xE0002000u)
    {
        // UG585 OTGSC bit 8 is the ID pin. The OTG adapter grounds it, the
        // PHY stays a host, and a D+ pull-up then wedges the PC's xHCI.
        if (!usb_device_plug_is_peripheral(reg(k_otg_sc)))
        {
            return ::hephaestus::hal::error::k_again;
        }
        // Clock first, then run. PHCD is legal while RS is clear, and a
        // viewport access in that state times out. A stuck RUN bit is
        // cleared only by the SLCR USB reset, which also clears the queues.
        release_phy_clock();
        // A leftover TermSelect (seen as 0x44) plus the pulldowns hides
        // the device. Clear it, with the transceiver non-driving, until
        // the pull-up bit reads back clear.
        std::uint8_t fn = 0;
        std::uint8_t otg = 0;
        bool idle = false;
        for (std::uint32_t attempt = 0; attempt < 4u && !idle; ++attempt)
        {
            if (!ulpi_write(0x05, 0x10u) || !ulpi_write(0x06, 0x1Fu) || !ulpi_write(0x05, 1u << 6))
            {
                continue;
            }
            idle = ulpi_read(0x04, &fn) && (fn & 0x04u) == 0u;
        }
        if (!idle)
        {
            return ::hephaestus::hal::error::k_again;
        }
        if (!ulpi_write(0x0C, 0xFEu) || !ulpi_write(0x0B, 0x01u) || !ulpi_write(0x0B, 0x06u))
        {
            return ::hephaestus::hal::error::k_again;
        }
        if (!ulpi_read(0x0A, &otg) || (otg & 0x06u) != 0x06u)
        {
            return ::hephaestus::hal::error::k_again;
        }
        if (!ulpi_write(0x0C, 0x06u) || !ulpi_read(0x0A, &otg) || (otg & 0x06u) != 0u)
        {
            if (!ulpi_write(0x0B, 0x06u))
            {
                // Pulldowns were not restored. The caller still retries the plug.
            }
            return ::hephaestus::hal::error::k_again;
        }
        if (!ulpi_write(0x05, 0x05u))
        {
            if (!ulpi_write(0x06, 0x07u) || !ulpi_write(0x0B, 0x06u))
            {
                // TermSelect or the pulldowns were left as the PHY reported them.
            }
            return ::hephaestus::hal::error::k_again;
        }
        reg(k_mode) = k_mode_cm_device | k_mode_slom;
        core_reset_queues();
        const std::int32_t ep0_after_reset = usb_ep0_init();
        if (ep0_after_reset != ::hephaestus::hal::error::k_ok)
        {
            return ep0_after_reset;
        }
        reg(k_device_addr) = 0;
        reg(k_intr) = k_sts_ui | k_sts_uei | k_sts_pci | k_sts_sei | k_sts_uri | k_sts_sli;
        reg(k_cmd) |= k_cmd_rs;
        std::uint32_t otgsc = reg(k_otg_sc);
        otgsc &= ~((1u << 16) | (1u << 17) | (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) |
                   (1u << 22));
        otgsc |= 1u << 3;
        reg(k_otg_sc) = otgsc;
        arm_usb_irq();
        s_started = true;
        return ::hephaestus::hal::error::k_ok;
    }
    reg(k_cmd) |= k_cmd_rs;
    arm_usb_irq();
    s_started = true;
    return ::hephaestus::hal::error::k_ok;
}

void usb_device_stop()
{
    if (!s_initialized)
    {
        return;
    }
    reg(k_cmd) &= ~k_cmd_rs;
    if (device_base() == 0xE0002000u)
    {
        // Drop TermSelect, then put the pulldowns back so a later CPU
        // reset cannot float D- and look like a low-speed device.
        if (!ulpi_write(0x06, 0x07) || !ulpi_write(0x0B, 0x06u))
        {
            // The PHY did not leave peripheral mode. The controller run bit is already clear.
        }
    }
    const std::int32_t bulk = usb_bulk_deinit(1);
    if (bulk != ::hephaestus::hal::error::k_ok)
    {
        // Bulk did not stop. The controller run bit is already clear.
    }
    core_flush_all();
    s_started = false;
    s_enumerated = false;
    s_resetting = false;
    s_suspended = false;
    s_pending_events = 0;
}

// ── events ───────────────────────────────────────────────────
std::int32_t usb_device_poll_event(usb_device_event* out_event)
{
    if (out_event == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    *out_event = usb_device_event::none;
    if (!s_initialized || !s_started)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    latch_hardware_events();

    // Deliver the Reset (and its Enumerated) before servicing SETUP so EP0 is
    // re-armed first.
    if ((s_pending_events & (k_event_reset | k_event_enumerated)) == 0u)
    {
        const std::int32_t rx = usb_device_process_rx_fifo();
        if (rx != ::hephaestus::hal::error::k_ok && rx != ::hephaestus::hal::error::k_no_data)
        {
            return rx;
        }
    }

    switch (take_pending_event())
    {
        case k_event_reset: *out_event = usb_device_event::reset; break;
        case k_event_enumerated: *out_event = usb_device_event::enumerated; break;
        case k_event_suspend: *out_event = usb_device_event::suspend; break;
        case k_event_resume: *out_event = usb_device_event::resume; break;
        case k_event_sof: *out_event = usb_device_event::sof; break;
        default: return ::hephaestus::hal::error::k_no_data;
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_device_process_rx_fifo()
{
    if (!s_initialized || !s_started)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    bool did_work = false;

    // Finish any EP0 stage that completed (status ZLP, data IN -> status OUT arm).
    if (usb_ep0_poll_in_complete() == ::hephaestus::hal::error::k_ok)
    {
        did_work = true;
    }

    std::uint8_t raw[8] = {};
    if (read_setup_packet(raw))
    {
        did_work = true;
        // The handler STALLs unsupported requests itself; that is not a poll failure.
        if (usb_ep0_handle_setup(parse_setup(raw)) != ::hephaestus::hal::error::k_ok)
        {
            // Unsupported requests stall inside the handler. A failed stall is retried.
        }
    }

    // Reap bulk IN/OUT completions (OUT packets are queued for usb_bulk_receive).
    usb_bulk_handle_in_interrupt();

    return did_work ? ::hephaestus::hal::error::k_ok : ::hephaestus::hal::error::k_no_data;
}

bool usb_device_enumerated()
{
    return s_enumerated;
}

// ── bulk ─────────────────────────────────────────────────────
std::int32_t usb_device_bulk_receive(std::uint8_t* buf, std::uint16_t max_len)
{
    std::uint16_t out_len = 0;
    const std::int32_t status = usb_bulk_receive(1, buf, max_len, &out_len);
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }
    return static_cast<std::int32_t>(out_len);
}

std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len)
{
    const std::int32_t status = usb_bulk_send(1, buf, len);
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }
    return static_cast<std::int32_t>(len);
}

// ── isr ──────────────────────────────────────────────────────
bool usb_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    if (gic_id != device_gic_id())
    {
        return false;
    }
    return service_usb_irq();
}
} // namespace hal
} // namespace hephaestus
