// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "mock_registers.hpp"

#include <algorithm>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
bool s_stalled = false;
std::uint8_t s_config_value = 0;
std::uint8_t s_deferred_address = 0;
bool s_address_pending = false;
bool s_bootloader_mode = false;

constexpr std::uint8_t k_req_dir_in = 0x80;
constexpr std::uint8_t k_req_type_mask = 0x60;
constexpr std::uint8_t k_req_type_standard = 0x00;
constexpr std::uint8_t k_req_recipient_mask = 0x1F;
constexpr std::uint8_t k_req_recipient_device = 0x00;
constexpr std::uint8_t k_req_recipient_interface = 0x01;
constexpr std::uint8_t k_req_recipient_endpoint = 0x02;
constexpr std::uint16_t k_feature_endpoint_halt = 0x0000;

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
std::int32_t usb_ep0_init()
{
    ++::hephaestus::test::g_usb_ep0_init_count;
    s_stalled = false;
    s_config_value = 0;
    s_deferred_address = 0;
    s_address_pending = false;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_handle_setup(const setup_packet& setup)
{
    ::hephaestus::test::g_usb_ep0_setup_calls.push_back({
        setup.bm_request_type,
        setup.b_request,
        setup.w_value,
        setup.w_index,
        setup.w_length,
    });

    s_stalled = false;

    if (!setup_shape_valid(setup))
    {
        usb_ep0_stall();
        return ::hephaestus::hal::error::k_invalid;
    }

    switch (setup.b_request)
    {
        case usb::k_req_get_descriptor:
        {
            std::uint8_t desc_type = static_cast<std::uint8_t>(setup.w_value >> 8);
            std::uint8_t desc_index = static_cast<std::uint8_t>(setup.w_value & 0xFF);

            const std::uint8_t* desc_data = nullptr;
            std::uint16_t desc_len = 0;

            switch (desc_type)
            {
                case usb::k_desc_type_device:
                    if (setup.w_index != 0)
                    {
                        break;
                    }
                    if (s_bootloader_mode)
                    {
                        desc_data = usb::k_bootloader_device_descriptor;
                        desc_len = usb::k_bootloader_device_descriptor_len;
                    }
                    else
                    {
                        desc_data = usb::k_device_descriptor;
                        desc_len = usb::k_device_descriptor_len;
                    }
                    break;
                case usb::k_desc_type_config:
                    if (setup.w_index != 0)
                    {
                        break;
                    }
                    desc_data = usb::k_config_descriptor;
                    desc_len = usb::k_config_descriptor_len;
                    break;
                case usb::k_desc_type_string:
                    if (desc_index != 0 && setup.w_index != usb::k_lang_id_english_us)
                    {
                        break;
                    }
                    // String descriptor index must be within the active string table.
                    // Out-of-range indices fall through to the desc_data==nullptr STALL path.
                    if (desc_index >= usb::k_string_desc_count)
                    {
                        break;
                    }
                    if (s_bootloader_mode)
                    {
                        desc_data = usb::k_bootloader_string_descriptors[desc_index].data;
                        desc_len = usb::k_bootloader_string_descriptors[desc_index].length;
                    }
                    else
                    {
                        desc_data = usb::k_string_descriptors[desc_index].data;
                        desc_len = usb::k_string_descriptors[desc_index].length;
                    }
                    break;
                default: break;
            }

            if (desc_data == nullptr)
            {
                usb_ep0_stall();
                return ::hephaestus::hal::error::k_invalid;
            }

            std::uint16_t tx_len = desc_len < setup.w_length ? desc_len : setup.w_length;
            return usb_ep0_send_data(desc_data, tx_len);
        }

        case usb::k_req_set_address:
        {
            s_deferred_address = static_cast<std::uint8_t>(setup.w_value & 0x7F);
            s_address_pending = true;
            std::int32_t status = usb_ep0_send_zlp();
            if (status != ::hephaestus::hal::error::k_ok)
            {
                s_address_pending = false;
                return status;
            }
            ::hephaestus::test::g_usb_ep0_ops.push_back(::hephaestus::test::ep0_op::apply_address);
            ::hephaestus::test::g_usb_ep0_applied_address = s_deferred_address;
            s_address_pending = false;
            return ::hephaestus::hal::error::k_ok;
        }

        case usb::k_req_set_configuration:
        {
            std::uint8_t config_val = static_cast<std::uint8_t>(setup.w_value & 0xFF);
            if (config_val > 1)
            {
                usb_ep0_stall();
                return ::hephaestus::hal::error::k_invalid;
            }
            s_config_value = config_val;
            if (config_val == 1)
            {
                const std::int32_t bulk = usb_bulk_init(1);
                if (::hephaestus::hal::error::is_error(bulk))
                {
                    return bulk;
                }
            }
            else
            {
                const std::int32_t bulk = usb_bulk_deinit(1);
                if (::hephaestus::hal::error::is_error(bulk))
                {
                    return bulk;
                }
            }
            return usb_ep0_send_zlp();
        }

        case usb::k_req_get_configuration:
        {
            std::uint8_t val = s_config_value;
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_get_status:
        {
            std::uint8_t status[2] = {0x00, 0x00};
            if (is_endpoint_in_request(setup) &&
                usb_bulk_is_halted(1, endpoint_address_is_in(setup.w_index)))
            {
                status[0] = 0x01;
            }
            std::uint16_t tx_len = 2 < setup.w_length ? 2 : setup.w_length;
            return usb_ep0_send_data(status, tx_len);
        }

        case usb::k_req_get_interface:
        {
            std::uint8_t val = 0;
            return usb_ep0_send_data(&val, 1);
        }

        case usb::k_req_set_interface: return usb_ep0_send_zlp();

        case usb::k_req_clear_feature:
        {
            const std::int32_t bulk = usb_bulk_clear_halt(1, endpoint_address_is_in(setup.w_index));
            if (::hephaestus::hal::error::is_error(bulk))
            {
                return bulk;
            }
            return usb_ep0_send_zlp();
        }

        case usb::k_req_set_feature:
        case usb::k_req_set_descriptor: usb_ep0_stall(); return ::hephaestus::hal::error::k_invalid;

        default: usb_ep0_stall(); return ::hephaestus::hal::error::k_invalid;
    }
}

std::int32_t usb_ep0_send_data(const std::uint8_t* data, std::uint16_t len)
{
    if (data == nullptr && len > 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (len > usb::k_ep0_max_packet)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::ep0_send_call call;
    call.length = len;
    if (len > 0)
    {
        call.data.assign(data, data + len);
    }
    ::hephaestus::test::g_usb_ep0_send_calls.push_back(call);

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_send_zlp()
{
    ::hephaestus::test::g_usb_ep0_ops.push_back(::hephaestus::test::ep0_op::send_zlp);
    ++::hephaestus::test::g_usb_ep0_zlp_count;

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_ep0_poll_in_complete()
{
    ++::hephaestus::test::g_usb_ep0_in_complete_count;
    if (s_address_pending)
    {
        ::hephaestus::test::g_usb_ep0_applied_address = s_deferred_address;
        s_address_pending = false;
    }
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_handle_in_interrupt() {}

std::int32_t usb_ep0_handle_status_out()
{
    return ::hephaestus::hal::error::k_ok;
}

void usb_ep0_stall()
{
    s_stalled = true;
    ++::hephaestus::test::g_usb_ep0_stall_count;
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
    s_address_pending = false;
}

std::uint8_t usb_ep0_get_configuration()
{
    return s_config_value;
}

std::uint8_t usb_ep0_get_deferred_address()
{
    return s_deferred_address;
}

void usb_ep0_set_bootloader_mode(bool enabled)
{
    s_bootloader_mode = enabled;
}

bool usb_ep0_bootloader_mode()
{
    return s_bootloader_mode;
}
} // namespace hal
} // namespace hephaestus
