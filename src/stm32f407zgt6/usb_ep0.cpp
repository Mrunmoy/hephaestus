// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_ep0.hpp"

#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_protocol_bridge.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
namespace usb = ::hephaestus::hal::usb;

constexpr std::uint32_t k_otg_fs_base = 0x50000000;
constexpr std::uint32_t k_otg_fs_device_base = 0x50000800;

// Device address register
constexpr std::uint32_t k_dcfg = 0x000;
constexpr std::uint32_t k_dcfg_dad_shift = 4;
constexpr std::uint32_t k_dcfg_dad_mask = 0x7FU << k_dcfg_dad_shift;
constexpr std::uint32_t k_dctl = 0x004;
constexpr std::uint32_t k_dctl_cginak = 1U << 8;

// bm_request_type fields
constexpr std::uint8_t k_req_dir_in = 0x80;
constexpr std::uint8_t k_req_type_mask = 0x60;
constexpr std::uint8_t k_req_type_standard = 0x00;
constexpr std::uint8_t k_req_recipient_mask = 0x1F;
constexpr std::uint8_t k_req_recipient_device = 0x00;
constexpr std::uint8_t k_req_recipient_interface = 0x01;
constexpr std::uint8_t k_req_recipient_endpoint = 0x02;

constexpr std::uint16_t k_feature_endpoint_halt = 0x0000;

// EP0 IN registers
constexpr std::uint32_t k_diepctl0 = 0x100;
constexpr std::uint32_t k_diepint0 = 0x108;
constexpr std::uint32_t k_dieptsiz0 = 0x110;
constexpr std::uint32_t k_dtxfsts0 = 0x118;
constexpr std::uint32_t k_diepempmsk = 0x034;

// EP0 OUT registers
constexpr std::uint32_t k_doepctl0 = 0x300;
constexpr std::uint32_t k_doepint0 = 0x308;
constexpr std::uint32_t k_doeptsiz0 = 0x310;

// Control bits
constexpr std::uint32_t k_grstctl = 0x010;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31;
constexpr std::uint32_t k_ep_dis = 1U << 30;
constexpr std::uint32_t k_ep_ena = 1U << 31;
constexpr std::uint32_t k_diepctl_naksts = 1U << 17;
constexpr std::uint32_t k_ep_stall = 1U << 21;
constexpr std::uint32_t k_cnak = 1U << 26;
constexpr std::uint32_t k_snak = 1U << 27;
constexpr std::uint32_t k_ep_usbaep = 1U << 15;
constexpr std::uint32_t k_diepint_xfrc = 1U << 0;
constexpr std::uint32_t k_diepint_epdisd = 1U << 1;
constexpr std::uint32_t k_diepint_ittxfe = 1U << 4;
constexpr std::uint32_t k_diepint_txfe = 1U << 7;
constexpr std::uint32_t k_diepint_inepne = 1U << 6;
constexpr std::uint32_t k_diepint_nak = 1U << 13;
constexpr std::uint32_t k_doepint_clear_mask = 0xFB7FU;
constexpr std::uint32_t k_ep0_mps64 = 0U;
constexpr std::uint32_t k_diepempmsk_ep0 = 1U;
constexpr std::uint32_t k_ep_disable_timeout = 10000U;

// FIFO address for EP0 IN
constexpr std::uint32_t k_otg_fs_fifo0 = 0x50001000;

enum class ep0_state : std::uint8_t
{
    idle,
    data_in,
    data_out,
    status_out,
    status_in,
    stalled,
};

// EP0 state (volatile: shared between main loop and interrupt/hardware contexts)
volatile bool s_stalled = false;
volatile std::uint8_t s_config_value = 0;
volatile std::uint8_t s_deferred_address = 0;
volatile bool s_address_pending = false;
volatile ep0_state s_state = ep0_state::idle;
bool s_bootloader_mode = false;
bool s_external_protocol = false;
std::uint8_t s_tx_buffer[usb::k_ep0_max_packet] = {};
std::uint16_t s_tx_length = 0;
std::uint16_t s_tx_offset = 0;

// External-protocol transfer tracking (IRQ producer, thread consumer).
volatile bool s_ext_in_pending = false;
volatile bool s_ext_out_pending = false;
volatile bool s_ext_status_out_armed = false;
std::uint8_t* s_ext_out_buffer = nullptr;
std::uint16_t s_ext_out_capacity = 0;
std::uint16_t s_ext_out_received = 0;
constexpr std::uint8_t k_xfer_queue_depth = 8;
::hephaestus::hal::usb_ep0_xfer_completion s_xfer_queue[k_xfer_queue_depth] = {};
volatile std::uint8_t s_xfer_head = 0;
volatile std::uint8_t s_xfer_tail = 0;

void push_xfer_completion(::hephaestus::hal::usb_ep0_xfer_kind kind, std::uint16_t actual_length,
                          bool cancelled)
{
    const std::uint8_t next = static_cast<std::uint8_t>((s_xfer_tail + 1U) % k_xfer_queue_depth);
    if (next == s_xfer_head)
    {
        // Drop oldest to keep reporting the newest ownership return.
        s_xfer_head = static_cast<std::uint8_t>((s_xfer_head + 1U) % k_xfer_queue_depth);
    }
    s_xfer_queue[s_xfer_tail].kind = kind;
    s_xfer_queue[s_xfer_tail].actual_length = actual_length;
    s_xfer_queue[s_xfer_tail].cancelled = cancelled;
    s_xfer_tail = next;
}

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void clear_global_in_nak()
{
    // Harmless if already clear. Covers a missed ENUMDNE so control IN
    // (descriptor data, SET_ADDRESS ZLP) is not stuck NAK'ing.
    reg(k_otg_fs_device_base + k_dctl) |= k_dctl_cginak;
}

void clear_control_in_nak()
{
    // DWC2 requires the control IN NAK to be cleared after the status OUT
    // phase. Leaving NAKSTS set can suppress subsequent SETUP interrupts.
    std::uint32_t diepctl = reg(k_otg_fs_device_base + k_diepctl0);
    if ((diepctl & k_diepctl_naksts) != 0)
    {
        diepctl &= ~k_ep_ena;
        diepctl |= k_cnak;
        reg(k_otg_fs_device_base + k_diepctl0) = diepctl;
    }
}

void flush_ep0_tx_fifo()
{
    std::uint32_t grstctl_addr = k_otg_fs_base + k_grstctl;
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(grstctl_addr) & k_grstctl_ahbidl) != 0)
        {
            break;
        }
    }

    // TXFNUM = 0 flushes the non-periodic / EP0 TxFIFO.
    reg(grstctl_addr) = k_grstctl_txfflsh;
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(grstctl_addr) & k_grstctl_txfflsh) == 0)
        {
            break;
        }
    }
}

void abort_ep0_in()
{
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;
    s_tx_length = 0;
    s_tx_offset = 0;

    if ((reg(k_otg_fs_device_base + k_diepctl0) & k_ep_ena) == 0)
    {
        return;
    }

    reg(k_otg_fs_device_base + k_diepctl0) |= k_snak;
    reg(k_otg_fs_device_base + k_diepctl0) |= k_ep_dis;
    for (std::uint32_t i = 0; i < k_ep_disable_timeout; ++i)
    {
        if ((reg(k_otg_fs_device_base + k_diepint0) & k_diepint_epdisd) != 0)
        {
            break;
        }
    }
    reg(k_otg_fs_device_base + k_diepint0) = k_diepint_epdisd | k_diepint_xfrc | k_diepint_ittxfe;
    flush_ep0_tx_fifo();
}

void fill_tx_fifo()
{
    if (s_tx_offset >= s_tx_length)
    {
        reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;
        return;
    }

    // ST Cube writes a whole max-packet (or remaining short packet) only
    // when DTXFSTS has room for every word. A partial fill plus a host IN
    // is ITTXFE / Linux EPROTO -71.
    const std::uint32_t remaining =
        static_cast<std::uint32_t>(s_tx_length) - static_cast<std::uint32_t>(s_tx_offset);
    const std::uint32_t needed_words = (remaining + 3U) / 4U;
    if ((reg(k_otg_fs_device_base + k_dtxfsts0) & 0xFFFFU) < needed_words)
    {
        return;
    }

    for (std::uint32_t i = 0; i < needed_words; ++i)
    {
        std::uint32_t word = 0;
        std::uint32_t bytes_left = remaining - (i * 4U);
        std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(&word, s_tx_buffer + s_tx_offset + (i * 4U), to_copy);
        reg(k_otg_fs_fifo0) = word;
        __asm volatile("dsb" ::: "memory");
    }
    s_tx_offset = s_tx_length;
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;
}

void arm_setup_out()
{
    // STUPCNT=3 reserves hardware space for three 8-byte SETUP packets.
    reg(k_otg_fs_device_base + k_doeptsiz0) = (3U << 29) | (1U << 19) | (3U * 8U);
    reg(k_otg_fs_device_base + k_doepctl0) |= (k_ep_ena | k_cnak);
    s_state = ep0_state::idle;
}

void configure_ep0_control_endpoints()
{
    // EP0 MPSIZ encoding: 0 means 64 bytes. Do not write SD0PID here; a
    // full DIEPCTL0 store that forces DATA0 fights the control engine's
    // DATA1 switch after SETUP and produces Linux EPROTO / -71.
    reg(k_otg_fs_device_base + k_diepctl0) = k_ep0_mps64 | k_ep_usbaep;
    reg(k_otg_fs_device_base + k_doepctl0) = k_ep0_mps64 | k_ep_usbaep;
}

void arm_status_out()
{
    // Control read status stage: host sends an OUT ZLP. ST Cube programs
    // XFRSIZ to maxpacket even for a zero-length status packet.
    reg(k_otg_fs_device_base + k_doeptsiz0) = (1U << 19) | usb::k_ep0_max_packet;
    reg(k_otg_fs_device_base + k_doepctl0) |= (k_ep_ena | k_cnak);
    // Keep s_state as data_in while an external IN payload is still draining so
    // DIEPINT.TXFE fill continues (Iris primes status OUT early).
    if (s_external_protocol && s_ext_in_pending && s_tx_offset < s_tx_length)
    {
        s_ext_status_out_armed = true;
    }
    else
    {
        s_state = ep0_state::status_out;
        s_ext_status_out_armed = false;
    }
}

void apply_deferred_address()
{
    std::uint32_t dcfg = reg(k_otg_fs_device_base + k_dcfg);
    dcfg &= ~k_dcfg_dad_mask;
    dcfg |= (static_cast<std::uint32_t>(s_deferred_address) << k_dcfg_dad_shift);
    reg(k_otg_fs_device_base + k_dcfg) = dcfg;
    s_address_pending = false;
}

bool ep0_in_busy()
{
    return (reg(k_otg_fs_device_base + k_diepctl0) & k_ep_ena) != 0;
}

void clear_ep0_in_transfer_complete()
{
    // These endpoint interrupt bits are write-one-to-clear. Clear stale
    // NAK state before arming the next control-IN transaction.
    reg(k_otg_fs_device_base + k_diepint0) = k_diepint_xfrc | k_diepint_inepne | k_diepint_nak;
}

std::int32_t send_ep0_data(const std::uint8_t* data, std::uint16_t len)
{
    if (ep0_in_busy())
    {
        abort_ep0_in();
    }
    if (ep0_in_busy())
    {
        return ::hephaestus::hal::error::k_busy;
    }

    clear_ep0_in_transfer_complete();
    std::memcpy(s_tx_buffer, data, len);
    s_tx_length = len;
    s_tx_offset = 0;

    // Configure transfer size
    reg(k_otg_fs_device_base + k_dieptsiz0) = (1U << 19) | len; // pktcnt=1, xfersize=len
    __asm volatile("dsb" ::: "memory");

    // Match ST USB_EPStartXfer: DIEPTSIZ, unmask TXFE, EPENA|CNAK.
    // The packet is written from DIEPINT.TXFE in usb_ep0_handle_in_interrupt.
    clear_global_in_nak();
    s_state = ep0_state::data_in;
    if (s_external_protocol)
    {
        s_ext_in_pending = true;
    }
    __asm volatile("dsb" ::: "memory");
    reg(k_otg_fs_device_base + k_diepctl0) |= (k_ep_ena | k_cnak);
    __asm volatile("dsb" ::: "memory");
    // Load the EP0 packet immediately after EPENA. Waiting only for TXFE races
    // Iris's early status-OUT prime and has left DIEPTSIZ programmed while the
    // FIFO stayed empty (host descriptor read -110/-71).
    if (len > 0)
    {
        fill_tx_fifo();
        if (s_tx_offset < s_tx_length)
        {
            reg(k_otg_fs_device_base + k_diepempmsk) |= k_diepempmsk_ep0;
        }
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t handle_get_descriptor(const ::hephaestus::hal::setup_packet& setup)
{
    std::uint8_t desc_type = static_cast<std::uint8_t>(setup.w_value >> 8);
    std::uint8_t desc_index = static_cast<std::uint8_t>(setup.w_value & 0xFF);

    const std::uint8_t* desc_data = nullptr;
    std::uint16_t desc_len = 0;

    switch (desc_type)
    {
        case ::hephaestus::hal::usb::k_desc_type_device:
            if (setup.w_index != 0)
            {
                break;
            }
            if (s_bootloader_mode)
            {
                desc_data = ::hephaestus::hal::usb::k_bootloader_device_descriptor;
                desc_len = ::hephaestus::hal::usb::k_bootloader_device_descriptor_len;
            }
            else
            {
                desc_data = ::hephaestus::hal::usb::k_device_descriptor;
                desc_len = ::hephaestus::hal::usb::k_device_descriptor_len;
            }
            break;

        case ::hephaestus::hal::usb::k_desc_type_config:
            if (setup.w_index != 0)
            {
                break;
            }
            desc_data = ::hephaestus::hal::usb::k_config_descriptor;
            desc_len = ::hephaestus::hal::usb::k_config_descriptor_len;
            break;

        case ::hephaestus::hal::usb::k_desc_type_string:
            if (desc_index != 0 && setup.w_index != ::hephaestus::hal::usb::k_lang_id_english_us)
            {
                break;
            }
            // String descriptor index must be within the active string table.
            // Out-of-range indices fall through to the desc_data==nullptr check below,
            // which will STALL the endpoint.
            if (desc_index >= ::hephaestus::hal::usb::k_string_desc_count)
            {
                break;
            }
            if (s_bootloader_mode)
            {
                desc_data =
                    ::hephaestus::hal::usb::k_bootloader_string_descriptors[desc_index].data;
                desc_len =
                    ::hephaestus::hal::usb::k_bootloader_string_descriptors[desc_index].length;
            }
            else
            {
                desc_data = ::hephaestus::hal::usb::k_string_descriptors[desc_index].data;
                desc_len = ::hephaestus::hal::usb::k_string_descriptors[desc_index].length;
            }
            break;

        default: break;
    }

    if (desc_data == nullptr)
    {
        ::hephaestus::hal::usb_ep0_stall();
        return ::hephaestus::hal::error::k_invalid;
    }

    // Truncate to w_length
    std::uint16_t tx_len = desc_len < setup.w_length ? desc_len : setup.w_length;
    return ::hephaestus::hal::usb_ep0_send_data(desc_data, tx_len);
}

std::int32_t handle_set_address(const ::hephaestus::hal::setup_packet& setup)
{
    s_deferred_address = static_cast<std::uint8_t>(setup.w_value & 0x7F);
    s_address_pending = true;

    // Arm the status-IN ZLP at address 0 first. The host still sends the
    // SET_ADDRESS status token to address 0; programming DAD before EPENA
    // can leave that token NAK'd. Apply DAD immediately after the ZLP is
    // armed (before XFRC), not after it completes, so Linux's following
    // GET_DESCRIPTOR at the new address does not see error -71.
    std::int32_t status = ::hephaestus::hal::usb_ep0_send_zlp();
    if (status != ::hephaestus::hal::error::k_ok)
    {
        s_address_pending = false;
        return status;
    }

    apply_deferred_address();
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t handle_set_configuration(const ::hephaestus::hal::setup_packet& setup)
{
    std::uint8_t config_val = static_cast<std::uint8_t>(setup.w_value & 0xFF);

    if (config_val > 1)
    {
        ::hephaestus::hal::usb_ep0_stall();
        return ::hephaestus::hal::error::k_invalid;
    }

    s_config_value = config_val;

    if (config_val == 1)
    {
        // Activate bulk endpoints
        const std::int32_t bulk = ::hephaestus::hal::usb_bulk_init(1);
        if (bulk != ::hephaestus::hal::error::k_ok)
        {
            return bulk;
        }
    }
    else
    {
        const std::int32_t bulk = ::hephaestus::hal::usb_bulk_deinit(1);
        if (bulk != ::hephaestus::hal::error::k_ok)
        {
            return bulk;
        }
    }

    return ::hephaestus::hal::usb_ep0_send_zlp();
}

bool is_standard_request(const ::hephaestus::hal::setup_packet& setup)
{
    return (setup.bm_request_type & k_req_type_mask) == k_req_type_standard;
}

bool is_device_in_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) != 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_device);
}

bool is_device_out_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) == 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_device);
}

bool is_interface_in_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) != 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_interface);
}

bool is_interface_out_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) == 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_interface);
}

bool is_endpoint_in_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) != 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_endpoint);
}

bool is_endpoint_out_request(const ::hephaestus::hal::setup_packet& setup)
{
    return ((setup.bm_request_type & k_req_dir_in) == 0) &&
           ((setup.bm_request_type & k_req_recipient_mask) == k_req_recipient_endpoint);
}

bool is_supported_endpoint_address(std::uint16_t w_index)
{
    std::uint8_t ep = static_cast<std::uint8_t>(w_index & 0x0F);
    std::uint8_t dir = static_cast<std::uint8_t>(w_index & 0x80);
    return ep == 1 && (dir == 0x00 || dir == 0x80);
}

bool endpoint_address_is_in(std::uint16_t w_index)
{
    return (w_index & 0x80U) != 0;
}

bool setup_shape_valid(const ::hephaestus::hal::setup_packet& setup)
{
    if (!is_standard_request(setup))
    {
        return false;
    }

    switch (setup.b_request)
    {
        case ::hephaestus::hal::usb::k_req_get_descriptor:
            return is_device_in_request(setup) && setup.w_length > 0;

        case ::hephaestus::hal::usb::k_req_set_address:
            return is_device_out_request(setup) && setup.w_value <= 127 && setup.w_index == 0 &&
                   setup.w_length == 0 && s_config_value == 0;

        case ::hephaestus::hal::usb::k_req_set_configuration:
            return is_device_out_request(setup) && setup.w_value <= 1 && setup.w_index == 0 &&
                   setup.w_length == 0;

        case ::hephaestus::hal::usb::k_req_get_configuration:
            return is_device_in_request(setup) && setup.w_value == 0 && setup.w_index == 0 &&
                   setup.w_length == 1;

        case ::hephaestus::hal::usb::k_req_get_status:
            if (setup.w_value != 0 || setup.w_length != 2)
            {
                return false;
            }
            if (is_device_in_request(setup))
            {
                return setup.w_index == 0;
            }
            if (is_interface_in_request(setup))
            {
                return setup.w_index == 0 && s_config_value != 0;
            }
            if (is_endpoint_in_request(setup))
            {
                return is_supported_endpoint_address(setup.w_index) && s_config_value != 0;
            }
            return false;

        case ::hephaestus::hal::usb::k_req_get_interface:
            return is_interface_in_request(setup) && setup.w_value == 0 && setup.w_index == 0 &&
                   setup.w_length == 1 && s_config_value != 0;

        case ::hephaestus::hal::usb::k_req_set_interface:
            return is_interface_out_request(setup) && setup.w_value == 0 && setup.w_index == 0 &&
                   setup.w_length == 0 && s_config_value != 0;

        case ::hephaestus::hal::usb::k_req_clear_feature:
            return is_endpoint_out_request(setup) && setup.w_value == k_feature_endpoint_halt &&
                   setup.w_length == 0 && is_supported_endpoint_address(setup.w_index) &&
                   s_config_value != 0;

        default: return true;
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
void usb_ep0_cancel_pending_transfers();

// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_ep0_init()
{
    s_stalled = false;
    s_config_value = 0;
    s_deferred_address = 0;
    s_address_pending = false;
    s_state = ep0_state::idle;
    s_ext_in_pending = false;
    s_ext_out_pending = false;
    s_ext_status_out_armed = false;
    s_ext_out_buffer = nullptr;
    s_ext_out_capacity = 0;
    s_ext_out_received = 0;
    // Preserve s_bootloaderMode and s_external_protocol across init.

    configure_ep0_control_endpoints();
    arm_setup_out();
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_set_bootloader_mode(bool enabled)
{
    s_bootloader_mode = enabled;
}

bool usb_ep0_bootloader_mode()
{
    return s_bootloader_mode;
}

// ── setup ────────────────────────────────────────────────────
std::int32_t usb_ep0_handle_setup(const setup_packet& setup)
{
    if (s_address_pending)
    {
        apply_deferred_address();
    }

    // A new SETUP aborts any incomplete control-IN (USB 2.0 8.5.3).
    abort_ep0_in();
    s_stalled = false;
    if (s_state == ep0_state::stalled)
    {
        s_state = ep0_state::idle;
    }

    if (!setup_shape_valid(setup))
    {
        usb_ep0_stall();
        return ::hephaestus::hal::error::k_invalid;
    }

    switch (setup.b_request)
    {
        case usb::k_req_get_descriptor: return handle_get_descriptor(setup);

        case usb::k_req_set_address: return handle_set_address(setup);

        case usb::k_req_set_configuration: return handle_set_configuration(setup);

        case usb::k_req_get_configuration:
        {
            std::uint8_t val = s_config_value;
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_get_status:
        {
            // Device/interface status is zero; endpoint status reports HALT in bit 0.
            std::uint8_t status[2] = {0x00, 0x00};
            if (is_endpoint_in_request(setup) &&
                ::hephaestus::hal::usb_bulk_is_halted(1, endpoint_address_is_in(setup.w_index)))
            {
                status[0] = 0x01;
            }
            std::uint16_t tx_len = 2 < setup.w_length ? 2 : setup.w_length;
            return usb_ep0_send_data(status, tx_len);
        }

        case usb::k_req_get_interface:
        {
            std::uint8_t val = 0; // Only alternate setting 0
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_set_interface:
            // Only alternate setting 0 supported
            return usb_ep0_send_zlp();

        case usb::k_req_clear_feature:
        {
            const std::int32_t halted =
                ::hephaestus::hal::usb_bulk_clear_halt(1, endpoint_address_is_in(setup.w_index));
            if (halted != ::hephaestus::hal::error::k_ok)
            {
                return halted;
            }
            return usb_ep0_send_zlp();
        }

        case usb::k_req_set_feature:
        case usb::k_req_set_descriptor: usb_ep0_stall(); return ::hephaestus::hal::error::k_invalid;

        default: usb_ep0_stall(); return ::hephaestus::hal::error::k_invalid;
    }
}

// ── data ─────────────────────────────────────────────────────
std::int32_t usb_ep0_send_data(const std::uint8_t* data, std::uint16_t len)
{
    if (data == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    // Restrict to a single packet. Multi-packet EP0 IN transfers require
    // a state machine that waits for each IN-complete before loading the
    // next chunk, which is not yet implemented.
    // TODO: add multi-packet EP0 IN state machine.
    if (len > usb::k_ep0_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    return send_ep0_data(data, len);
}

std::int32_t usb_ep0_send_zlp()
{
    if (ep0_in_busy())
    {
        abort_ep0_in();
    }
    if (ep0_in_busy())
    {
        return ::hephaestus::hal::error::k_busy;
    }

    clear_ep0_in_transfer_complete();
    s_tx_length = 0;
    s_tx_offset = 0;
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;

    // Configure DIEPTSIZ: pktcnt=1, xfersize=0 (zero-length packet)
    reg(k_otg_fs_device_base + k_dieptsiz0) = (1U << 19);
    __asm volatile("dsb" ::: "memory");

    clear_global_in_nak();
    __asm volatile("dsb" ::: "memory");
    reg(k_otg_fs_device_base + k_diepctl0) |= (k_ep_ena | k_cnak);
    __asm volatile("dsb" ::: "memory");

    s_state = ep0_state::status_in;
    if (s_external_protocol)
    {
        s_ext_in_pending = true;
        // Apply DAD immediately after EPENA. Waiting until XFRC leaves a
        // window where the host addresses the next SETUP at the new address
        // before firmware commits DCFG.DAD (seen as -32 on the wire).
        // The status token is already committed to the old address by EPENA.
        // USB 2.0 §9.4.6 / Iris software state still wait for status complete.
        if (s_address_pending)
        {
            apply_deferred_address();
        }
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_poll_in_complete()
{
    std::uint32_t diepint = reg(k_otg_fs_device_base + k_diepint0);
    if ((diepint & k_diepint_xfrc) == 0)
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    reg(k_otg_fs_device_base + k_diepint0) = k_diepint_xfrc;
    if (s_external_protocol)
    {
        const ep0_state completed_state = s_state;
        const std::uint16_t actual = s_tx_length;
        s_ext_in_pending = false;
        push_xfer_completion(usb_ep0_xfer_kind::in_complete, actual, false);
        if (completed_state == ep0_state::status_in)
        {
            // DAD was applied when the status ZLP was armed (send_zlp).
            // Hardware readiness for the next SETUP; Chapter 9 stays in Iris.
            if (s_address_pending)
            {
                apply_deferred_address();
            }
            arm_setup_out();
        }
        else if (completed_state == ep0_state::data_in)
        {
            reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;
            // Iris already primed status OUT; flip the visible stage now.
            if (s_ext_status_out_armed)
            {
                s_state = ep0_state::status_out;
                s_ext_status_out_armed = false;
            }
        }
        return ::hephaestus::hal::error::k_ok;
    }

    if (s_state == ep0_state::status_in)
    {
        if (s_address_pending)
        {
            apply_deferred_address();
        }
        arm_setup_out();
        return ::hephaestus::hal::error::k_ok;
    }

    if (s_state == ep0_state::data_in)
    {
        reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;
        arm_status_out();
        return ::hephaestus::hal::error::k_ok;
    }

    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_handle_in_interrupt()
{
    std::uint32_t diepint = reg(k_otg_fs_device_base + k_diepint0);
    std::uint32_t emp_msk = reg(k_otg_fs_device_base + k_diepempmsk) & k_diepempmsk_ep0;
    // Iris primes status OUT while EP0 IN data is still draining (USB 2.0 §8.5.3.3).
    // arm_status_out() switches s_state to status_out; TXFE fill must still run off the
    // pending IN payload, not the Chapter 9 stage enum.
    const bool in_payload_pending =
        (s_state == ep0_state::data_in) ||
        (s_external_protocol && s_ext_in_pending && (s_tx_offset < s_tx_length));
    if ((emp_msk != 0) && ((diepint & k_diepint_txfe) != 0) && in_payload_pending)
    {
        fill_tx_fifo();
    }

    if ((diepint & k_diepint_ittxfe) != 0)
    {
        reg(k_otg_fs_device_base + k_diepint0) = k_diepint_ittxfe;
    }

    if ((diepint & k_diepint_xfrc) != 0)
    {
        if (usb_ep0_poll_in_complete() != ::hephaestus::hal::error::k_ok)
        {
            // The IN completion was not consumed. The next poll retries it.
        }
    }
}

// ── status ───────────────────────────────────────────────────
std::int32_t usb_ep0_handle_status_out()
{
    if (s_external_protocol)
    {
        if (!s_ext_out_pending && s_state != ep0_state::status_out &&
            s_state != ep0_state::data_in && s_state != ep0_state::data_out)
        {
            return ::hephaestus::hal::error::k_no_data;
        }
        clear_control_in_nak();
        s_ext_out_pending = false;
        const std::uint16_t actual = s_ext_out_received;
        s_ext_out_buffer = nullptr;
        s_ext_out_capacity = 0;
        s_ext_out_received = 0;
        push_xfer_completion(usb_ep0_xfer_kind::out_complete, actual, false);
        arm_setup_out();
        return ::hephaestus::hal::error::k_ok;
    }

    if (s_state != ep0_state::status_out && s_state != ep0_state::data_in)
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    clear_control_in_nak();
    arm_setup_out();
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_stall()
{
    reg(k_otg_fs_device_base + k_diepctl0) |= k_ep_stall;
    reg(k_otg_fs_device_base + k_doepctl0) |= k_ep_stall;
    s_stalled = true;
    s_state = ep0_state::stalled;
}

bool usb_ep0_is_stalled()
{
    return s_stalled;
}

void usb_ep0_reset()
{
    if (s_external_protocol)
    {
        usb_ep0_cancel_pending_transfers();
    }
    s_stalled = false;
    s_config_value = 0;
    s_deferred_address = 0;
    s_address_pending = false;
    s_state = ep0_state::idle;
    s_tx_length = 0;
    s_tx_offset = 0;
    s_ext_in_pending = false;
    s_ext_out_pending = false;
    s_ext_status_out_armed = false;
    s_ext_out_buffer = nullptr;
    s_ext_out_capacity = 0;
    s_ext_out_received = 0;
    reg(k_otg_fs_device_base + k_diepint0) = 0xFB7FU;
    reg(k_otg_fs_device_base + k_doepint0) = k_doepint_clear_mask;
    reg(k_otg_fs_device_base + k_diepempmsk) &= ~k_diepempmsk_ep0;

    std::uint32_t dcfg = reg(k_otg_fs_device_base + k_dcfg);
    dcfg &= ~k_dcfg_dad_mask;
    reg(k_otg_fs_device_base + k_dcfg) = dcfg;

    configure_ep0_control_endpoints();
}

// ── query ────────────────────────────────────────────────────
std::uint8_t usb_ep0_get_configuration()
{
    return s_config_value;
}

std::uint8_t usb_ep0_get_deferred_address()
{
    return s_deferred_address;
}

// ── external protocol bridge (F407 Iris pilot) ───────────────
void usb_ep0_set_external_protocol(bool enabled)
{
    s_external_protocol = enabled;
}

bool usb_ep0_external_protocol()
{
    return s_external_protocol;
}

void usb_ep0_defer_address(std::uint8_t address)
{
    s_deferred_address = static_cast<std::uint8_t>(address & 0x7FU);
    s_address_pending = true;
}

std::int32_t usb_ep0_arm_status_out()
{
    s_ext_out_pending = true;
    s_ext_out_buffer = nullptr;
    s_ext_out_capacity = 0;
    s_ext_out_received = 0;
    arm_status_out();
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_arm_out_data(std::uint8_t* buffer, std::uint16_t max_len)
{
    if (buffer == nullptr && max_len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (max_len > usb::k_ep0_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    s_ext_out_buffer = buffer;
    s_ext_out_capacity = max_len;
    s_ext_out_received = 0;
    s_ext_out_pending = true;
    // Match status-OUT programming: XFRSIZ to max packet so a short packet ends the stage.
    reg(k_otg_fs_device_base + k_doeptsiz0) = (1U << 19) | usb::k_ep0_max_packet;
    reg(k_otg_fs_device_base + k_doepctl0) |= (k_ep_ena | k_cnak);
    s_state = ep0_state::data_out;
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_arm_for_setup()
{
    arm_setup_out();
}

void usb_ep0_cancel_pending_transfers()
{
    if (s_ext_in_pending)
    {
        // If the host already finished the IN (XFRC set), report completion
        // rather than a cancel. Otherwise Iris drops post_status actions such
        // as SET_ADDRESS when the next SETUP shares the same IRQ.
        if (usb_ep0_poll_in_complete() == ::hephaestus::hal::error::k_ok)
        {
            // Completed and queued for the external protocol owner.
        }
        else if (s_ext_in_pending)
        {
            abort_ep0_in();
            s_ext_in_pending = false;
            push_xfer_completion(usb_ep0_xfer_kind::in_complete, 0, true);
        }
    }
    if (s_ext_out_pending)
    {
        s_ext_out_pending = false;
        s_ext_out_buffer = nullptr;
        s_ext_out_capacity = 0;
        s_ext_out_received = 0;
        push_xfer_completion(usb_ep0_xfer_kind::out_complete, 0, true);
    }
}

bool usb_ep0_take_xfer_completion(usb_ep0_xfer_completion* out)
{
    if (out == nullptr || s_xfer_head == s_xfer_tail)
    {
        return false;
    }
    *out = s_xfer_queue[s_xfer_head];
    s_xfer_head = static_cast<std::uint8_t>((s_xfer_head + 1U) % k_xfer_queue_depth);
    return true;
}

std::int32_t usb_ep0_push_out_data(const std::uint8_t* data, std::uint16_t len)
{
    if (!s_external_protocol)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len == 0)
    {
        return usb_ep0_handle_status_out();
    }
    if (!s_ext_out_pending || s_ext_out_buffer == nullptr || len > s_ext_out_capacity)
    {
        usb_ep0_stall();
        if (s_ext_out_pending)
        {
            s_ext_out_pending = false;
            push_xfer_completion(usb_ep0_xfer_kind::out_complete, 0, true);
        }
        return ::hephaestus::hal::error::k_invalid;
    }
    std::memcpy(s_ext_out_buffer, data, len);
    s_ext_out_received = len;
    return usb_ep0_handle_status_out();
}
} // namespace hal
} // namespace hephaestus
