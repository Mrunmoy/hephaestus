// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB1 EP0 control transfer engine (ChipIdea device controller).
// Phase 45. Polling-only; SETUP is delivered by usb_device_process_rx_fifo() (usb.cpp).
//
// Supported standard requests: GET_DESCRIPTOR (device/config/string), SET_ADDRESS,
// SET_CONFIGURATION, GET_CONFIGURATION, GET_STATUS, GET_INTERFACE, SET_INTERFACE,
// CLEAR_FEATURE / SET_FEATURE (ENDPOINT_HALT on EP1). Everything else STALLs.

#include "hephaestus/hal/usb_ep0.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "usb_device_internal.hpp"

// ── file-local ───────────────────────────────────────────────
namespace
{
using namespace hephaestus::hal::zynqusb;

enum class ep0_state : std::uint8_t
{
    idle,
    data_in,
    status_in,
    status_out,
    stalled,
};

constexpr std::uint8_t k_req_type_mask = 0x60;
constexpr std::uint8_t k_req_type_standard = 0x00;
constexpr std::uint8_t k_recipient_mask = 0x1F;
constexpr std::uint8_t k_recipient_device = 0x00;
constexpr std::uint8_t k_recipient_interface = 0x01;
constexpr std::uint8_t k_recipient_endpoint = 0x02;
constexpr std::uint16_t k_feature_endpoint_halt = 0;

ep0_state s_state = ep0_state::idle;
bool s_stalled = false;
bool s_bootloader_mode = false;
std::uint8_t s_config_value = 0;
std::uint8_t s_deferred_address = 0;

void configure_ep0_hardware()
{
    // Control endpoint, both directions enabled. Writing the type fields to 0 is the
    // control type; stall bits clear.
    reg(k_endpt_ctrl0) = k_ctrl_rx_enable | k_ctrl_tx_enable | k_ctrl_rx_toggle_reset |
                         k_ctrl_tx_toggle_reset | (k_ep_type_control << k_ctrl_rx_type_shift) |
                         (k_ep_type_control << k_ctrl_tx_type_shift);
}

void abort_ep0_transfers()
{
    xfer_cancel(0, true);
    xfer_cancel(0, false);
}

std::int32_t arm_status_out()
{
    const std::int32_t st = xfer_start(0, false, nullptr, k_max_packet);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    s_state = ep0_state::status_out;
    return ::hephaestus::hal::error::k_ok;
}

bool is_endpoint_request(const ::hephaestus::hal::setup_packet& setup)
{
    return (setup.bm_request_type & k_recipient_mask) == k_recipient_endpoint;
}

// Only EP1 IN/OUT exist in the descriptors.
bool endpoint_valid(std::uint16_t w_index)
{
    return (w_index & 0x7Fu) == 1u && (w_index & 0xFF70u) == 0u;
}

bool endpoint_is_in(std::uint16_t w_index)
{
    return (w_index & 0x80u) != 0u;
}

// Validate bm_request_type direction / recipient for each supported request.
bool setup_shape_valid(const ::hephaestus::hal::setup_packet& setup)
{
    if ((setup.bm_request_type & k_req_type_mask) != k_req_type_standard)
    {
        return false;
    }
    const bool device_to_host =
        (setup.bm_request_type & ::hephaestus::hal::usb::k_req_dir_device_to_host) != 0u;
    const std::uint8_t recipient = setup.bm_request_type & k_recipient_mask;

    switch (setup.b_request)
    {
        case ::hephaestus::hal::usb::k_req_get_descriptor:
            return device_to_host && recipient == k_recipient_device;
        case ::hephaestus::hal::usb::k_req_set_address:
            return !device_to_host && recipient == k_recipient_device && setup.w_index == 0 &&
                   setup.w_length == 0 && setup.w_value <= 127u;
        case ::hephaestus::hal::usb::k_req_set_configuration:
            return !device_to_host && recipient == k_recipient_device && setup.w_index == 0 &&
                   setup.w_length == 0;
        case ::hephaestus::hal::usb::k_req_get_configuration:
            return device_to_host && recipient == k_recipient_device && setup.w_value == 0 &&
                   setup.w_index == 0 && setup.w_length == 1;
        case ::hephaestus::hal::usb::k_req_get_status: return device_to_host && setup.w_value == 0;
        case ::hephaestus::hal::usb::k_req_get_interface:
            return device_to_host && recipient == k_recipient_interface && setup.w_length == 1;
        case ::hephaestus::hal::usb::k_req_set_interface:
            return !device_to_host && recipient == k_recipient_interface && setup.w_length == 0;
        case ::hephaestus::hal::usb::k_req_clear_feature:
        case ::hephaestus::hal::usb::k_req_set_feature:
            return !device_to_host && recipient == k_recipient_endpoint && setup.w_length == 0 &&
                   setup.w_value == k_feature_endpoint_halt && endpoint_valid(setup.w_index);
        default: return false;
    }
}

std::int32_t handle_get_descriptor(const ::hephaestus::hal::setup_packet& setup)
{
    const std::uint8_t desc_type = static_cast<std::uint8_t>(setup.w_value >> 8);
    const std::uint8_t desc_index = static_cast<std::uint8_t>(setup.w_value & 0xFF);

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
            if (setup.w_index != 0 || desc_index != 0)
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

    const std::uint16_t tx_len = desc_len < setup.w_length ? desc_len : setup.w_length;
    return ::hephaestus::hal::usb_ep0_send_data(desc_data, tx_len);
}

std::int32_t handle_set_address(const ::hephaestus::hal::setup_packet& setup)
{
    s_deferred_address = static_cast<std::uint8_t>(setup.w_value & 0x7Fu);
    // USBADRA ("advance"): the controller latches the new address only after the host
    // acknowledges the status-stage IN ZLP, so that token is still answered at
    // address 0. The ZLP must be primed after this write.
    reg(k_device_addr) =
        (static_cast<std::uint32_t>(s_deferred_address) << k_dev_addr_shift) | k_dev_addr_usb_adra;
    const std::int32_t st = ::hephaestus::hal::usb_ep0_send_zlp();
    if (st != ::hephaestus::hal::error::k_ok)
    {
        reg(k_device_addr) = 0;
        s_deferred_address = 0;
    }
    return st;
}

std::int32_t handle_set_configuration(const ::hephaestus::hal::setup_packet& setup)
{
    const std::uint8_t config_val = static_cast<std::uint8_t>(setup.w_value & 0xFF);
    if (config_val > 1)
    {
        ::hephaestus::hal::usb_ep0_stall();
        return ::hephaestus::hal::error::k_invalid;
    }

    s_config_value = config_val;
    const std::int32_t bulk = (config_val == 1) ? ::hephaestus::hal::usb_bulk_init(1)
                                                : ::hephaestus::hal::usb_bulk_deinit(1);
    if (bulk != ::hephaestus::hal::error::k_ok)
    {
        return bulk;
    }
    return ::hephaestus::hal::usb_ep0_send_zlp();
}

std::int32_t handle_set_feature(const ::hephaestus::hal::setup_packet& setup, bool halted)
{
    const std::uint8_t ep = static_cast<std::uint8_t>(setup.w_index & 0x7Fu);
    const bool in = endpoint_is_in(setup.w_index);
    if (halted)
    {
        ::hephaestus::hal::usb_bulk_set_halt(ep, in, true);
    }
    else
    {
        [[maybe_unused]] const std::int32_t cleared =
            ::hephaestus::hal::usb_bulk_clear_halt(ep, in);
        if (cleared != ::hephaestus::hal::error::k_ok)
        {
            return cleared;
        }
    }
    return ::hephaestus::hal::usb_ep0_send_zlp();
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_ep0_init()
{
    s_stalled = false;
    s_config_value = 0;
    s_deferred_address = 0;
    s_state = ep0_state::idle;
    // s_bootloaderMode is preserved (set before start).

    abort_ep0_transfers();
    configure_ep0_hardware();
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
    // A new SETUP aborts any incomplete control transfer (USB 2.0 8.5.3). The
    // controller also clears an EP0 stall on SETUP; mirror that in software state.
    abort_ep0_transfers();
    s_stalled = false;
    s_state = ep0_state::idle;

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
            const std::uint8_t val = s_config_value;
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_get_status:
        {
            // Device/interface status is zero; endpoint status reports HALT in bit 0.
            std::uint8_t status[2] = {0x00, 0x00};
            if (is_endpoint_request(setup))
            {
                if (!endpoint_valid(setup.w_index))
                {
                    usb_ep0_stall();
                    return ::hephaestus::hal::error::k_invalid;
                }
                if (usb_bulk_is_halted(1, endpoint_is_in(setup.w_index)))
                {
                    status[0] = 0x01;
                }
            }
            const std::uint16_t tx_len = 2 < setup.w_length ? 2 : setup.w_length;
            return usb_ep0_send_data(status, tx_len);
        }

        case usb::k_req_get_interface:
        {
            const std::uint8_t val = 0; // only alternate setting 0
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_set_interface:
            if (setup.w_value != 0)
            {
                usb_ep0_stall();
                return ::hephaestus::hal::error::k_invalid;
            }
            return usb_ep0_send_zlp();

        case usb::k_req_clear_feature: return handle_set_feature(setup, false);

        case usb::k_req_set_feature: return handle_set_feature(setup, true);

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
    // Single-packet data stage only (multi-packet EP0 IN is not implemented, matching
    // the STM32 HAL contract).
    if (len > usb::k_ep0_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    xfer_cancel(0, true);
    const std::int32_t st = xfer_start(0, true, data, len);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    s_state = ep0_state::data_in;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_send_zlp()
{
    xfer_cancel(0, true);
    const std::int32_t st = xfer_start(0, true, nullptr, 0);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    s_state = ep0_state::status_in;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_poll_in_complete()
{
    if (s_state == ep0_state::status_out)
    {
        std::uint16_t got = 0;
        const xfer_state x = xfer_poll(0, false, &got);
        if (x == xfer_state::active || x == xfer_state::idle)
        {
            return ::hephaestus::hal::error::k_no_data;
        }
        s_state = ep0_state::idle;
        return ::hephaestus::hal::error::k_ok;
    }

    if (s_state != ep0_state::data_in && s_state != ep0_state::status_in)
    {
        return ::hephaestus::hal::error::k_no_data;
    }

    const xfer_state x = xfer_poll(0, true, nullptr);
    if (x == xfer_state::active || x == xfer_state::idle)
    {
        return ::hephaestus::hal::error::k_no_data;
    }
    if (x == xfer_state::error)
    {
        s_state = ep0_state::idle;
        return ::hephaestus::hal::error::k_io;
    }

    if (s_state == ep0_state::status_in)
    {
        // Address (if any) was latched by hardware after this ZLP was acknowledged.
        s_state = ep0_state::idle;
        return ::hephaestus::hal::error::k_ok;
    }

    // Data stage finished: arm the zero-length OUT status stage.
    return arm_status_out();
}

void usb_ep0_handle_in_interrupt()
{
    if (usb_ep0_poll_in_complete() != ::hephaestus::hal::error::k_ok)
    {
        // The IN completion was not consumed. The next poll retries it.
    }
}

// ── status ───────────────────────────────────────────────────
std::int32_t usb_ep0_handle_status_out()
{
    if (s_state != ep0_state::status_out && s_state != ep0_state::data_in)
    {
        return ::hephaestus::hal::error::k_no_data;
    }
    xfer_cancel(0, false);
    xfer_cancel(0, true);
    s_state = ep0_state::idle;
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_stall()
{
    abort_ep0_transfers();
    reg(k_endpt_ctrl0) |= (k_ctrl_rx_stall | k_ctrl_tx_stall);
    s_stalled = true;
    s_state = ep0_state::stalled;
}

bool usb_ep0_is_stalled()
{
    return s_stalled;
}

void usb_ep0_reset()
{
    s_stalled = false;
    s_config_value = 0;
    s_deferred_address = 0;
    s_state = ep0_state::idle;
    abort_ep0_transfers();
    reg(k_device_addr) = 0;
    configure_ep0_hardware();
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
} // namespace hal
} // namespace hephaestus
