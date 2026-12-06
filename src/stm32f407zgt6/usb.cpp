// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb.hpp"

#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "hephaestus/hal/usb_fifo_layout.hpp"
#include "hephaestus/hal/usb_protocol_bridge.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
namespace usb = ::hephaestus::hal::usb;

constexpr std::uint32_t k_otg_fs_base = 0x50000000;
constexpr std::uint32_t k_otg_fs_device_base = 0x50000800;
constexpr std::uint32_t k_otg_fs_pcgcctl_base = 0x50000E00;

constexpr std::uint32_t k_gahbcfg = 0x008;
constexpr std::uint32_t k_gusbcfg = 0x00C;
constexpr std::uint32_t k_grstctl = 0x010;
constexpr std::uint32_t k_gintsts = 0x014;
constexpr std::uint32_t k_gintmsk = 0x018;
constexpr std::uint32_t k_diepmsk = 0x010;
constexpr std::uint32_t k_doepmsk = 0x014;
constexpr std::uint32_t k_daintmsk = 0x01C;
constexpr std::uint32_t k_grxstsp = 0x020;
constexpr std::uint32_t k_grxfsiz = 0x024;
constexpr std::uint32_t k_dieptxf0 = 0x028;
constexpr std::uint32_t k_gccfg = 0x038;
constexpr std::uint32_t k_otg_fs_fifo_base = 0x50001000;

constexpr std::uint32_t k_dcfg = 0x000;
constexpr std::uint32_t k_dctl = 0x004;
constexpr std::uint32_t k_doepint0 = 0x308;
constexpr std::uint32_t k_doepint_xfrc = 1U << 0;
constexpr std::uint32_t k_doepint_stup = 1U << 3;
constexpr std::uint32_t k_doepint_otepspr = 1U << 5;

constexpr std::uint32_t k_grstctl_csrst = 1U << 0;
constexpr std::uint32_t k_grstctl_rxfflsh = 1U << 4;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5;
constexpr std::uint32_t k_grstctl_txfnum_shift = 6;
constexpr std::uint32_t k_grstctl_txfnum_all = 0x10U << k_grstctl_txfnum_shift;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31;

constexpr std::uint32_t k_gahbcfg_gint = 1U << 0;

constexpr std::uint32_t k_gusbcfg_physel = 1U << 6;
constexpr std::uint32_t k_gusbcfg_trdt_shift = 10;
constexpr std::uint32_t k_gusbcfg_trdt_mask = 0xFU << k_gusbcfg_trdt_shift;
constexpr std::uint32_t k_gusbcfg_fhmod = 1U << 29;
constexpr std::uint32_t k_gusbcfg_fdmod = 1U << 30;

constexpr std::uint32_t k_gccfg_pwrdwn = 1U << 16;
constexpr std::uint32_t k_gccfg_vbusasen = 1U << 18;
constexpr std::uint32_t k_gccfg_vbusbsen = 1U << 19;
constexpr std::uint32_t k_gccfg_novbussens = 1U << 21;

constexpr std::uint32_t k_dcfg_dspd_mask = 0x3U;
constexpr std::uint32_t k_dcfg_dspd_full_speed = 0x3U;
constexpr std::uint32_t k_dcfg_dad_shift = 4;
constexpr std::uint32_t k_dcfg_dad_mask = 0x7FU << k_dcfg_dad_shift;

constexpr std::uint32_t k_dctl_sdis = 1U << 1;
constexpr std::uint32_t k_dctl_cginak = 1U << 8;
constexpr std::uint32_t k_gintsts_cmod_host = 1U << 0;
constexpr std::uint32_t k_diemsk_xfrcm = 1U << 0;
constexpr std::uint32_t k_diemsk_epdm = 1U << 1;
constexpr std::uint32_t k_doemsk_stupm = 1U << 3;
constexpr std::uint32_t k_doemsk_otepsprm = 1U << 5;
constexpr std::uint32_t k_usb_fs_irq = 67;
constexpr std::uint32_t k_nvic_iser = 0xE000E100;
constexpr std::uint32_t k_nvic_icer = 0xE000E180;
constexpr std::uint32_t k_nvic_ipr = 0xE000E400;

constexpr std::uint32_t k_gint_sof = 1U << 3;
constexpr std::uint32_t k_gint_rxflvl = 1U << 4;
constexpr std::uint32_t k_gint_usbsusp = 1U << 11;
constexpr std::uint32_t k_gint_usbrst = 1U << 12;
constexpr std::uint32_t k_gint_enumdne = 1U << 13;
constexpr std::uint32_t k_gint_iepint = 1U << 18;
constexpr std::uint32_t k_gint_oepint = 1U << 19;
constexpr std::uint32_t k_gint_wkuint = 1U << 31;

constexpr std::uint32_t k_grxsts_epnum_mask = 0x0FU;
constexpr std::uint32_t k_grxsts_bcnt_shift = 4;
constexpr std::uint32_t k_grxsts_bcnt_mask = 0x7FFU << k_grxsts_bcnt_shift;
constexpr std::uint32_t k_grxsts_pktsts_shift = 17;
constexpr std::uint32_t k_grxsts_pktsts_mask = 0x0FU << k_grxsts_pktsts_shift;
constexpr std::uint32_t k_pktsts_global_out_nak = 1;
constexpr std::uint32_t k_pktsts_out_data = 2;
constexpr std::uint32_t k_pktsts_out_complete = 3;
constexpr std::uint32_t k_pktsts_setup_complete = 4;
constexpr std::uint32_t k_pktsts_setup_data = 6;

constexpr std::uint32_t k_reset_timeout_loops = 500000;

bool s_initialized = false;
bool s_started = false;
volatile bool s_enumerated = false;
volatile bool s_in_isr = false;
volatile std::uint32_t s_pending_events = 0;
::hephaestus::hal::setup_packet s_pending_setup{};
bool s_has_pending_setup = false;
std::uint16_t s_rx_fifo_words = 0;
std::uint16_t s_ep0_tx_fifo_words = 0;

constexpr std::uint32_t k_event_reset = 1U << 0;
constexpr std::uint32_t k_event_enumerated = 1U << 1;
constexpr std::uint32_t k_event_suspend = 1U << 2;
constexpr std::uint32_t k_event_resume = 1U << 3;
constexpr std::uint32_t k_event_sof = 1U << 4;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool wait_for_bit_set(std::uint32_t addr, std::uint32_t mask)
{
    for (std::uint32_t i = 0; i < k_reset_timeout_loops; ++i)
    {
        if ((reg(addr) & mask) == mask)
        {
            return true;
        }
    }
    return false;
}

bool wait_for_bit_clear(std::uint32_t addr, std::uint32_t mask)
{
    for (std::uint32_t i = 0; i < k_reset_timeout_loops; ++i)
    {
        if ((reg(addr) & mask) == 0)
        {
            return true;
        }
    }
    return false;
}

std::uint32_t usb_turnaround_from_core_clock()
{
    // ST USB_SetTurnaroundTime for full-speed: TRDT=6 when HCLK >= 32 MHz.
    if (system_core_clock >= 32000000U)
    {
        return 6U;
    }
    return 9U;
}

void apply_force_device_mode_and_turnaround()
{
    std::uint32_t gusbcfg = reg(k_otg_fs_base + k_gusbcfg);
    gusbcfg &= ~k_gusbcfg_fhmod;
    gusbcfg |= k_gusbcfg_fdmod;
    gusbcfg &= ~k_gusbcfg_trdt_mask;
    gusbcfg |= (usb_turnaround_from_core_clock() << k_gusbcfg_trdt_shift);
    reg(k_otg_fs_base + k_gusbcfg) = gusbcfg;
}

std::int32_t core_soft_reset()
{
    std::uint32_t grstctl_addr = k_otg_fs_base + k_grstctl;
    if (!wait_for_bit_set(grstctl_addr, k_grstctl_ahbidl))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }

    reg(grstctl_addr) |= k_grstctl_csrst;
    if (!wait_for_bit_clear(grstctl_addr, k_grstctl_csrst))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flush_rx_fifo()
{
    std::uint32_t grstctl_addr = k_otg_fs_base + k_grstctl;
    reg(grstctl_addr) |= k_grstctl_rxfflsh;
    if (!wait_for_bit_clear(grstctl_addr, k_grstctl_rxfflsh))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t flush_tx_fifos()
{
    std::uint32_t grstctl_addr = k_otg_fs_base + k_grstctl;
    reg(grstctl_addr) = (reg(grstctl_addr) & ~(0x1FU << k_grstctl_txfnum_shift)) |
                        k_grstctl_txfnum_all | k_grstctl_txfflsh;
    if (!wait_for_bit_clear(grstctl_addr, k_grstctl_txfflsh))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

void reset_device_address()
{
    std::uint32_t dcfg = reg(k_otg_fs_device_base + k_dcfg);
    dcfg &= ~k_dcfg_dad_mask;
    reg(k_otg_fs_device_base + k_dcfg) = dcfg;
}

void read_rx_fifo(std::uint8_t* dst, std::uint16_t byte_count)
{
    std::uint32_t word_count = (byte_count + 3U) / 4U;
    for (std::uint32_t i = 0; i < word_count; ++i)
    {
        std::uint32_t word = reg(k_otg_fs_fifo_base);
        std::uint32_t bytes_left = static_cast<std::uint32_t>(byte_count) - (i * 4U);
        std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(dst + (i * 4U), &word, to_copy);
    }
}

void drain_rx_fifo(std::uint16_t byte_count)
{
    std::uint32_t word_count = (byte_count + 3U) / 4U;
    for (std::uint32_t i = 0; i < word_count; ++i)
    {
        [[maybe_unused]] volatile std::uint32_t word = reg(k_otg_fs_fifo_base);
    }
}

::hephaestus::hal::setup_packet parse_setup_packet(const std::uint8_t* raw)
{
    ::hephaestus::hal::setup_packet setup{};
    setup.bm_request_type = raw[0];
    setup.b_request = raw[1];
    setup.w_value = static_cast<std::uint16_t>(raw[2]) | (static_cast<std::uint16_t>(raw[3]) << 8);
    setup.w_index = static_cast<std::uint16_t>(raw[4]) | (static_cast<std::uint16_t>(raw[5]) << 8);
    setup.w_length = static_cast<std::uint16_t>(raw[6]) | (static_cast<std::uint16_t>(raw[7]) << 8);
    return setup;
}

// ST Cube dispatches SETUP from DOEPINT.STUP after copying 8 bytes on
// GRXSTSP PKTSTS=6. PKTSTS=4 is not always pushed into the Rx FIFO, so
// waiting only for that status leaves GET_DESCRIPTOR unanswered (-71).
std::int32_t dispatch_pending_setup()
{
    if (!s_has_pending_setup)
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    // External protocol owner (Iris) consumes SETUP via usb_device_take_pending_setup.
    if (::hephaestus::hal::usb_ep0_external_protocol())
    {
        return ::hephaestus::hal::error::k_ok;
    }

    s_has_pending_setup = false;
    return usb_ep0_handle_setup(s_pending_setup);
}

std::int32_t dispatch_setup_if_complete()
{
    std::uint32_t doepint = reg(k_otg_fs_device_base + k_doepint0);
    if ((doepint & k_doepint_stup) != 0)
    {
        reg(k_otg_fs_device_base + k_doepint0) = k_doepint_stup | k_doepint_xfrc;
        // USB 2.0 §5.5.5: a new SETUP aborts pending EP0 Data/Status stages.
        // Harvest a completed EP0 IN (e.g. SET_ADDRESS status ZLP) before
        // cancel so Iris still sees transfer_complete and can leave Default
        // before the next standard request is dispatched.
        if (::hephaestus::hal::usb_ep0_external_protocol())
        {
            const std::int32_t poll_status = ::hephaestus::hal::usb_ep0_poll_in_complete();
            if (poll_status == ::hephaestus::hal::error::k_ok ||
                poll_status == ::hephaestus::hal::error::k_no_data)
            {
                ::hephaestus::hal::usb_ep0_cancel_pending_transfers();
            }
        }
        return dispatch_pending_setup();
    }

    return ::hephaestus::hal::error::k_no_data;
}

std::int32_t handle_out_data_status(std::uint8_t ep_num, std::uint16_t byte_count)
{
    if (ep_num == 0)
    {
        if (::hephaestus::hal::usb_ep0_external_protocol())
        {
            std::int32_t status = ::hephaestus::hal::error::k_ok;
            if (byte_count == 0)
            {
                status = ::hephaestus::hal::usb_ep0_push_out_data(nullptr, 0);
            }
            else if (byte_count > usb::k_ep0_max_packet)
            {
                drain_rx_fifo(byte_count);
                ::hephaestus::hal::usb_ep0_stall();
                status = ::hephaestus::hal::error::k_invalid;
            }
            else
            {
                std::uint8_t packet[usb::k_ep0_max_packet] = {};
                read_rx_fifo(packet, byte_count);
                status = ::hephaestus::hal::usb_ep0_push_out_data(packet, byte_count);
            }
            if (status == ::hephaestus::hal::error::k_ok)
            {
                reg(k_otg_fs_device_base + k_doepint0) = k_doepint_xfrc;
            }
            return status;
        }

        if (byte_count > 0)
        {
            drain_rx_fifo(byte_count);
            ::hephaestus::hal::usb_ep0_stall();
            return ::hephaestus::hal::error::k_invalid;
        }
        std::int32_t status = ::hephaestus::hal::usb_ep0_handle_status_out();
        if (status == ::hephaestus::hal::error::k_ok)
        {
            // Status OUT can complete through GRXSTSP without OTEPSPR. Clear
            // the sticky XFRC bit so unmasked OEPINT does not re-enter the ISR.
            reg(k_otg_fs_device_base + k_doepint0) = k_doepint_xfrc;
        }
        return status;
    }

    if (byte_count > usb::k_bulk_max_packet)
    {
        drain_rx_fifo(byte_count);
        if (::hephaestus::hal::usb_bulk_rearm_out(ep_num) != ::hephaestus::hal::error::k_ok)
        {
            // The oversized packet was dropped. OUT may stay idle until the next rearm.
        }
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint8_t packet[usb::k_bulk_max_packet] = {};
    if (byte_count > 0)
    {
        read_rx_fifo(packet, byte_count);
    }

    const std::int32_t queue_status =
        ::hephaestus::hal::usb_bulk_queue_received_packet(ep_num, packet, byte_count);
    const std::int32_t rearmed = ::hephaestus::hal::usb_bulk_rearm_out(ep_num);
    if (queue_status != ::hephaestus::hal::error::k_ok)
    {
        return queue_status;
    }
    return rearmed;
}

void init_usb_pins()
{
    ::hephaestus::hal::rcc_enable_gpio_clock(::hephaestus::hal::gpio_port::A);

    ::hephaestus::hal::gpio_config dm{};
    dm.port = ::hephaestus::hal::gpio_port::A;
    dm.pin = 11;
    dm.mode = ::hephaestus::hal::pin_mode::alternate_function;
    dm.pull = ::hephaestus::hal::pull_mode::none;
    dm.speed = ::hephaestus::hal::output_speed::very_high;
    dm.alternate_function = 10;
    ::hephaestus::hal::gpio_init(dm);

    ::hephaestus::hal::gpio_config dp = dm;
    dp.pin = 12;
    ::hephaestus::hal::gpio_init(dp);
}

void apply_endpoint_masks()
{
    reg(k_otg_fs_device_base + k_diepmsk) = k_diemsk_xfrcm | k_diemsk_epdm;
    reg(k_otg_fs_device_base + k_doepmsk) = k_doemsk_stupm | k_doemsk_otepsprm;
    reg(k_otg_fs_device_base + k_daintmsk) = (1U << 0) | (1U << 16);
}

void apply_fifo_map()
{
    if (s_rx_fifo_words == 0 || s_ep0_tx_fifo_words == 0)
    {
        return;
    }
    reg(k_otg_fs_base + k_grxfsiz) = s_rx_fifo_words;
    reg(k_otg_fs_base + k_dieptxf0) =
        (static_cast<std::uint32_t>(s_ep0_tx_fifo_words) << 16) | s_rx_fifo_words;
}

void enable_usb_irq()
{
    // Match the STM32 reference PCD priority so EP0 control responses are
    // not delayed behind application-level peripheral work.
    reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr)[k_usb_fs_irq] = 0x50;
    reg(k_nvic_iser + (k_usb_fs_irq / 32U) * 4U) = 1U << (k_usb_fs_irq % 32U);
}

void disable_usb_irq()
{
    reg(k_nvic_icer + (k_usb_fs_irq / 32U) * 4U) = 1U << (k_usb_fs_irq % 32U);
}

std::uint32_t take_pending_event()
{
    std::uint32_t primask = 0;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    std::uint32_t pending = s_pending_events;
    if (pending != 0)
    {
        std::uint32_t selected = pending & (~pending + 1U);
        s_pending_events &= ~selected;
        pending = selected;
    }
    __asm volatile("msr primask, %0" ::"r"(primask) : "memory");
    return pending;
}
} // namespace

namespace hephaestus
{
namespace hal
{
extern "C" void otg_fs_irq_handler()
{
    if (!s_initialized || !s_started)
    {
        return;
    }

    s_in_isr = true;

    // ST Cube services RXFLVL/OEPINT (SETUP -> USB_EPStartXfer) before
    // IEPINT (TXFE -> WriteEmptyTxFifo). Filling EP0 IN before the SETUP
    // dispatch leaves DIEPEMPMSK unarmed for the new packet.
    // Service EP0 IN (XFRC / TXFE) before the shared poll path so a completed
    // status-IN ZLP is harvested before a same-IRQ SETUP cancel runs.
    usb_ep0_handle_in_interrupt();
    usb_bulk_handle_in_interrupt();
    usb_device_event event = usb_device_event::none;
    const std::int32_t polled = usb_device_poll_event(&event);
    if (polled != ::hephaestus::hal::error::k_ok && polled != ::hephaestus::hal::error::k_no_data)
    {
        event = usb_device_event::none;
    }
    switch (event)
    {
        case usb_device_event::reset: s_pending_events |= k_event_reset; break;
        case usb_device_event::enumerated: s_pending_events |= k_event_enumerated; break;
        case usb_device_event::suspend: s_pending_events |= k_event_suspend; break;
        case usb_device_event::resume: s_pending_events |= k_event_resume; break;
        case usb_device_event::sof: s_pending_events |= k_event_sof; break;
        case usb_device_event::none: break;
    }

    s_in_isr = false;
}

// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_device_init(const usb_device_config& config)
{
    std::uint32_t fifo_total = static_cast<std::uint32_t>(config.rx_fifo_words) +
                               static_cast<std::uint32_t>(config.ep0_tx_fifo_words) +
                               usb::k_bulk_tx_fifo_words;
    if (config.rx_fifo_words == 0 || config.ep0_tx_fifo_words == 0 ||
        fifo_total > usb::k_otg_fs_fifo_words)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    rcc_enable_usb_fs_clock();
    init_usb_pins();

    reg(k_otg_fs_pcgcctl_base) = 0;

    reg(k_otg_fs_base + k_gahbcfg) = 0;

    std::uint32_t gusbcfg = reg(k_otg_fs_base + k_gusbcfg);
    gusbcfg |= k_gusbcfg_physel;
    reg(k_otg_fs_base + k_gusbcfg) = gusbcfg;

    std::int32_t reset_status = core_soft_reset();
    if (reset_status != ::hephaestus::hal::error::k_ok)
    {
        rcc_disable_usb_fs_clock();
        return reset_status;
    }

    // CSRST restores GUSBCFG.TRDT to its reset value (5). Program force-device
    // mode and the ST FS turnaround (6 at 168 MHz HCLK) after the reset.
    apply_force_device_mode_and_turnaround();
    if (!wait_for_bit_clear(k_otg_fs_base + k_gintsts, k_gintsts_cmod_host))
    {
        rcc_disable_usb_fs_clock();
        return ::hephaestus::hal::error::k_timed_out;
    }

    std::uint32_t gccfg = reg(k_otg_fs_base + k_gccfg);
    gccfg |= k_gccfg_pwrdwn;
    if (config.vbus_sensing)
    {
        gccfg &= ~k_gccfg_novbussens;
        gccfg |= k_gccfg_vbusbsen;
    }
    else
    {
        gccfg |= k_gccfg_novbussens;
        gccfg &= ~(k_gccfg_vbusasen | k_gccfg_vbusbsen);
    }
    reg(k_otg_fs_base + k_gccfg) = gccfg;

    std::uint32_t dcfg = reg(k_otg_fs_device_base + k_dcfg);
    dcfg &= ~k_dcfg_dspd_mask;
    dcfg |= k_dcfg_dspd_full_speed;
    reg(k_otg_fs_device_base + k_dcfg) = dcfg;

    s_rx_fifo_words = config.rx_fifo_words;
    s_ep0_tx_fifo_words = config.ep0_tx_fifo_words;
    apply_fifo_map();

    reg(k_otg_fs_base + k_gintsts) = 0xFFFFFFFFU;

    std::uint32_t gint_mask = k_gint_rxflvl | k_gint_usbrst | k_gint_enumdne | k_gint_usbsusp |
                              k_gint_wkuint | k_gint_iepint | k_gint_oepint;
    if (config.sof_interrupt)
    {
        gint_mask |= k_gint_sof;
    }
    reg(k_otg_fs_base + k_gintmsk) = gint_mask;
    apply_endpoint_masks();
    reg(k_otg_fs_base + k_gahbcfg) |= k_gahbcfg_gint;

    reg(k_otg_fs_device_base + k_dctl) |= k_dctl_sdis;

    s_initialized = true;
    s_started = false;
    s_enumerated = false;
    s_pending_events = 0;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_device_start()
{
    if (!s_initialized)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    reg(k_otg_fs_device_base + k_dctl) &= ~k_dctl_sdis;
    s_started = true;
    enable_usb_irq();
    return ::hephaestus::hal::error::k_ok;
}

void usb_device_stop()
{
    if (!s_initialized)
    {
        return;
    }

    disable_usb_irq();
    reg(k_otg_fs_device_base + k_dctl) |= k_dctl_sdis;
    s_started = false;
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

    if (!s_in_isr)
    {
        std::uint32_t event = take_pending_event();
        if ((event & k_event_reset) != 0)
        {
            *out_event = usb_device_event::reset;
        }
        else if ((event & k_event_enumerated) != 0)
        {
            *out_event = usb_device_event::enumerated;
        }
        else if ((event & k_event_suspend) != 0)
        {
            *out_event = usb_device_event::suspend;
        }
        else if ((event & k_event_resume) != 0)
        {
            *out_event = usb_device_event::resume;
        }
        else if (event != 0)
        {
            *out_event = usb_device_event::sof;
        }
        if (event != 0)
        {
            return ::hephaestus::hal::error::k_ok;
        }

        // OTG register and FIFO servicing is IRQ-owned. The foreground
        // service only consumes events produced by OTG_FS_IRQHandler;
        // touching GINTSTS or GRXSTSP here races setup/data handling.
        return ::hephaestus::hal::error::k_no_data;
    }

    std::uint32_t pending = reg(k_otg_fs_base + k_gintsts) & reg(k_otg_fs_base + k_gintmsk);

    // Handle bus reset and speed-enum before SETUP/IN work. After reset the
    // OTG core sets global IN NAK; GET_DESCRIPTOR and SET_ADDRESS status are
    // IN tokens and stay NAK until DCTL.CGINAK. Linux reports that as
    // descriptor read error -71 (EPROTO).
    if ((pending & k_gint_usbrst) != 0)
    {
        reg(k_otg_fs_base + k_gintsts) = k_gint_usbrst;
        s_enumerated = false;
        reset_device_address();
        if (flush_rx_fifo() != ::hephaestus::hal::error::k_ok ||
            flush_tx_fifos() != ::hephaestus::hal::error::k_ok)
        {
            // A FIFO flush timed out. EP0 setup still runs so the bus reset completes.
        }
        apply_fifo_map();
        apply_endpoint_masks();
        usb_bulk_reset_fifo_map();
        const std::int32_t bulk_stopped = usb_bulk_deinit(1);
        if (bulk_stopped != ::hephaestus::hal::error::k_ok)
        {
            // Bulk did not stop. EP0 reset still runs so the bus reset completes.
        }
        usb_ep0_reset();
        s_has_pending_setup = false;
        if (usb_ep0_init() != ::hephaestus::hal::error::k_ok)
        {
            // EP0 did not re-arm. The reset event is still reported.
        }
        *out_event = usb_device_event::reset;
        s_pending_events |= k_event_reset;
        // Fall through so ENUMDNE, RXFLVL, and SETUP in this IRQ are not
        // deferred. Cube handles reset, enum, then RX/EP interrupts in one
        // pass; returning here can process SETUP while GINAK is still set.
    }

    if ((pending & k_gint_enumdne) != 0)
    {
        reg(k_otg_fs_base + k_gintsts) = k_gint_enumdne;
        apply_force_device_mode_and_turnaround();
        reg(k_otg_fs_device_base + k_dctl) |= k_dctl_cginak;
        s_enumerated = true;
        *out_event = usb_device_event::enumerated;
        // Fall through so a SETUP already in the Rx FIFO is handled in
        // this poll. Returning here left GET_DESCRIPTOR sitting unhandled.
    }

    // Apply deferred SET_ADDRESS before dispatching a later SETUP.
    std::int32_t ep0_status = usb_ep0_poll_in_complete();
    if (ep0_status != ::hephaestus::hal::error::k_ok &&
        ep0_status != ::hephaestus::hal::error::k_no_data)
    {
        return ep0_status;
    }

    std::int32_t rx_status = usb_device_process_rx_fifo();
    if (rx_status != ::hephaestus::hal::error::k_ok &&
        rx_status != ::hephaestus::hal::error::k_no_data)
    {
        return rx_status;
    }

    // A control-read status OUT is a zero-length packet. DWC2 reports it
    // through OTEPSPR rather than placing an OUT-data record in the Rx
    // FIFO on some core revisions. Consume both representations through
    // the same EP0 state transition.
    std::uint32_t doepint = reg(k_otg_fs_device_base + k_doepint0);
    if ((doepint & k_doepint_otepspr) != 0)
    {
        reg(k_otg_fs_device_base + k_doepint0) = k_doepint_otepspr | k_doepint_xfrc;
        std::int32_t status_out = usb_ep0_handle_status_out();
        if (status_out != ::hephaestus::hal::error::k_ok &&
            status_out != ::hephaestus::hal::error::k_no_data)
        {
            return status_out;
        }
    }

    std::int32_t setup_status = dispatch_setup_if_complete();
    if (setup_status != ::hephaestus::hal::error::k_ok &&
        setup_status != ::hephaestus::hal::error::k_no_data)
    {
        return setup_status;
    }

    if (*out_event == usb_device_event::enumerated || *out_event == usb_device_event::reset)
    {
        return ::hephaestus::hal::error::k_ok;
    }

    if (pending == 0)
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    if ((pending & k_gint_usbsusp) != 0)
    {
        reg(k_otg_fs_base + k_gintsts) = k_gint_usbsusp;
        *out_event = usb_device_event::suspend;
        return ::hephaestus::hal::error::k_ok;
    }

    if ((pending & k_gint_wkuint) != 0)
    {
        reg(k_otg_fs_base + k_gintsts) = k_gint_wkuint;
        *out_event = usb_device_event::resume;
        return ::hephaestus::hal::error::k_ok;
    }

    if ((pending & k_gint_sof) != 0)
    {
        reg(k_otg_fs_base + k_gintsts) = k_gint_sof;
        *out_event = usb_device_event::sof;
        return ::hephaestus::hal::error::k_ok;
    }

    reg(k_otg_fs_base + k_gintsts) = pending;
    return ::hephaestus::hal::error::k_no_data;
}

std::int32_t usb_device_process_rx_fifo()
{
    if (!s_initialized || !s_started)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    bool did_work = false;
    std::int32_t result = ::hephaestus::hal::error::k_ok;

    while ((reg(k_otg_fs_base + k_gintsts) & k_gint_rxflvl) != 0)
    {
        std::uint32_t status = reg(k_otg_fs_base + k_grxstsp);
        std::uint8_t ep_num = static_cast<std::uint8_t>(status & k_grxsts_epnum_mask);
        std::uint16_t byte_count =
            static_cast<std::uint16_t>((status & k_grxsts_bcnt_mask) >> k_grxsts_bcnt_shift);
        std::uint32_t pkt_status = (status & k_grxsts_pktsts_mask) >> k_grxsts_pktsts_shift;
        did_work = true;

        switch (pkt_status)
        {
            case k_pktsts_setup_data:
            {
                if (ep_num != 0 || byte_count != 8)
                {
                    drain_rx_fifo(byte_count);
                    usb_ep0_stall();
                    result = ::hephaestus::hal::error::k_invalid;
                    break;
                }

                std::uint8_t raw_setup[8] = {};
                read_rx_fifo(raw_setup, sizeof(raw_setup));
                s_pending_setup = parse_setup_packet(raw_setup);
                s_has_pending_setup = true;
                break;
            }

            case k_pktsts_out_data:
            {
                std::int32_t out_status = handle_out_data_status(ep_num, byte_count);
                if (out_status != ::hephaestus::hal::error::k_ok &&
                    result == ::hephaestus::hal::error::k_ok)
                {
                    result = out_status;
                }
                break;
            }

            case k_pktsts_out_complete:
            case k_pktsts_global_out_nak:
            case k_pktsts_setup_complete:
                // Cube dispatches SETUP from DOEPINT.STUP after PKTSTS=6 copies
                // the 8 bytes. Programming EP0 IN from PKTSTS=4 can start the
                // IN stage before the core has switched the PID to DATA1.
                break;

            default:
                drain_rx_fifo(byte_count);
                result = ::hephaestus::hal::error::k_invalid;
                break;
        }
    }

    if (!did_work)
    {
        return ::hephaestus::hal::error::k_no_data;
    }
    return result;
}

bool usb_device_enumerated()
{
    return s_enumerated;
}

bool usb_device_take_pending_setup(setup_packet* out)
{
    if (out == nullptr || !s_has_pending_setup || !usb_ep0_external_protocol())
    {
        return false;
    }
    *out = s_pending_setup;
    s_has_pending_setup = false;
    return true;
}

// ── bulk ─────────────────────────────────────────────────────
std::int32_t usb_device_bulk_receive(std::uint8_t* buf, std::uint16_t max_len)
{
    std::uint16_t out_len = 0;
    std::int32_t status = usb_bulk_receive(1, buf, max_len, &out_len);
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }

    return static_cast<std::int32_t>(out_len);
}

std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len)
{
    std::int32_t status = usb_bulk_send(1, buf, len);
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }

    return static_cast<std::int32_t>(len);
}
} // namespace hal
} // namespace hephaestus
