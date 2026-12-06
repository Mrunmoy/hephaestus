// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/usb_host.hpp"
#include "mock_registers.hpp"

#include <cstring>
#include <vector>

// ── file-local ───────────────────────────────────────────────
namespace
{
enum class stick_phase
{
    cbw,
    data_out,
    data_in,
    csw,
};

stick_phase g_phase = stick_phase::cbw;
std::uint32_t g_tag = 0;
std::uint32_t g_xfer = 0;
bool g_data_in = false;
std::uint8_t g_opcode = 0;
std::uint32_t g_lba = 0;
std::uint32_t g_count = 0;
std::vector<std::uint8_t> g_data_in_buf;

std::uint32_t read_le32(const std::uint8_t* p)
{
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

std::uint32_t read_be32(const std::uint8_t* p)
{
    return (static_cast<std::uint32_t>(p[0]) << 24) | (static_cast<std::uint32_t>(p[1]) << 16) |
           (static_cast<std::uint32_t>(p[2]) << 8) | static_cast<std::uint32_t>(p[3]);
}

void write_le32(std::uint8_t* p, std::uint32_t v)
{
    p[0] = static_cast<std::uint8_t>(v);
    p[1] = static_cast<std::uint8_t>(v >> 8);
    p[2] = static_cast<std::uint8_t>(v >> 16);
    p[3] = static_cast<std::uint8_t>(v >> 24);
}

void write_be32(std::uint8_t* p, std::uint32_t v)
{
    p[0] = static_cast<std::uint8_t>(v >> 24);
    p[1] = static_cast<std::uint8_t>(v >> 16);
    p[2] = static_cast<std::uint8_t>(v >> 8);
    p[3] = static_cast<std::uint8_t>(v);
}

void ensure_disk()
{
    const std::size_t need =
        static_cast<std::size_t>(::hephaestus::test::g_usb_host_msc_sectors) * 512u;
    if (::hephaestus::test::g_usb_host_msc_disk.size() != need)
    {
        ::hephaestus::test::g_usb_host_msc_disk.assign(need, 0);
    }
}

void handle_cbw(const std::uint8_t* cbw)
{
    g_tag = read_le32(cbw + 4);
    g_xfer = read_le32(cbw + 8);
    g_data_in = (cbw[12] & 0x80u) != 0;
    g_opcode = cbw[15];
    g_lba = read_be32(cbw + 17);
    g_count = (static_cast<std::uint32_t>(cbw[22]) << 8) | cbw[23];
    g_data_in_buf.clear();

    if (g_opcode == 0x03)
    {
        g_data_in_buf.assign(18, 0);
        g_data_in_buf[0] = 0x70;
        g_data_in_buf[7] = 10;
    }
    else if (g_opcode == 0x12)
    {
        g_data_in_buf.assign(36, 0);
        g_data_in_buf[0] = 0x00;
        g_data_in_buf[1] = 0x80;
        std::memcpy(g_data_in_buf.data() + 8, "MSOS    USBMSC  ", 16);
    }
    else if (g_opcode == 0x25)
    {
        g_data_in_buf.assign(8, 0);
        write_be32(g_data_in_buf.data(), ::hephaestus::test::g_usb_host_msc_sectors - 1u);
        write_be32(g_data_in_buf.data() + 4, 512);
    }
    else if (g_opcode == 0x28)
    {
        ensure_disk();
        const std::uint32_t bytes = g_count * 512u;
        const std::size_t off = static_cast<std::size_t>(g_lba) * 512u;
        if (off + bytes <= ::hephaestus::test::g_usb_host_msc_disk.size())
        {
            g_data_in_buf.assign(::hephaestus::test::g_usb_host_msc_disk.begin() +
                                     static_cast<std::ptrdiff_t>(off),
                                 ::hephaestus::test::g_usb_host_msc_disk.begin() +
                                     static_cast<std::ptrdiff_t>(off + bytes));
        }
    }

    if (g_xfer == 0)
    {
        g_phase = stick_phase::csw;
    }
    else if (g_data_in)
    {
        g_phase = stick_phase::data_in;
    }
    else
    {
        g_phase = stick_phase::data_out;
    }
}
} // namespace

namespace hephaestus
{
namespace test
{
void enable_mock_usb_msc_stick(std::uint32_t sectors)
{
    g_usb_host_msc_stick = true;
    g_usb_host_msc_sectors = sectors == 0 ? 64 : sectors;
    g_usb_host_init_status = 0;
    g_usb_host_wait_status = 0;
    g_usb_host_enum_status = 0;
    g_usb_host_device_present = true;
    ensure_disk();
    g_phase = stick_phase::cbw;
}
} // namespace test
} // namespace hephaestus

namespace hephaestus
{
namespace hal
{
std::int32_t usb_host_init()
{
    ++::hephaestus::test::g_usb_host_init_count;
    if (::hephaestus::test::g_usb_host_init_status == ::hephaestus::hal::error::k_ok)
    {
        ::hephaestus::test::g_usb_host_initialized = true;
    }
    g_phase = stick_phase::cbw;
    return ::hephaestus::test::g_usb_host_init_status;
}

void usb_host_stop()
{
    ++::hephaestus::test::g_usb_host_stop_count;
    ::hephaestus::test::g_usb_host_initialized = false;
    g_phase = stick_phase::cbw;
}

std::int32_t usb_host_wait_device(std::uint32_t timeout_ms)
{
    ++::hephaestus::test::g_usb_host_wait_count;
    ::hephaestus::test::g_usb_host_wait_timeout_ms = timeout_ms;
    if (!::hephaestus::test::g_usb_host_initialized)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (::hephaestus::test::g_usb_host_wait_status == ::hephaestus::hal::error::k_ok)
    {
        ::hephaestus::test::g_usb_host_device_present = true;
    }
    return ::hephaestus::test::g_usb_host_wait_status;
}

bool usb_host_device_present()
{
    return ::hephaestus::test::g_usb_host_device_present;
}

std::int32_t usb_host_enumerate_msc(usb_host_msc_info* info)
{
    if (info == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (!::hephaestus::test::g_usb_host_initialized ||
        !::hephaestus::test::g_usb_host_device_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    if (::hephaestus::test::g_usb_host_enum_status != ::hephaestus::hal::error::k_ok)
    {
        return ::hephaestus::test::g_usb_host_enum_status;
    }
    info->address = 1;
    info->configuration = 1;
    info->interface = 0;
    info->bulk_out_ep = 1;
    info->bulk_in_ep = 2;
    info->bulk_out_max_packet = 64;
    info->bulk_in_max_packet = 64;
    info->ep0_max_packet = 64;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_host_control(const usb_setup_packet& setup, void* /* data */,
                              std::uint16_t /* len */)
{
    ::hephaestus::test::g_usb_host_control_calls.push_back(
        {setup.bm_request_type, setup.b_request, setup.w_value, setup.w_index, setup.w_length});
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t usb_host_bulk_out(std::uint8_t ep, const void* data, std::uint32_t len)
{
    ::hephaestus::test::g_usb_host_bulk_calls.push_back({ep, len, false});
    if (!::hephaestus::test::g_usb_host_msc_stick)
    {
        return static_cast<std::int32_t>(len);
    }
    if (data == nullptr && len != 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
    if (g_phase == stick_phase::cbw && len == 31)
    {
        handle_cbw(bytes);
        return static_cast<std::int32_t>(len);
    }
    if (g_phase == stick_phase::data_out && g_opcode == 0x2A)
    {
        ensure_disk();
        const std::size_t off = static_cast<std::size_t>(g_lba) * 512u;
        if (off + len <= ::hephaestus::test::g_usb_host_msc_disk.size())
        {
            std::memcpy(::hephaestus::test::g_usb_host_msc_disk.data() + off, bytes, len);
        }
        g_phase = stick_phase::csw;
        return static_cast<std::int32_t>(len);
    }
    return ::hephaestus::hal::error::k_io;
}

std::uint32_t usb_host_debug_hprt()
{
    return ::hephaestus::test::g_usb_host_initialized ? 0x1001u : 0u;
}

std::uint32_t usb_host_debug_hcint(std::uint8_t)
{
    return 0;
}

std::uint32_t usb_host_debug_hfnum()
{
    return 0;
}

std::int32_t usb_host_bulk_in(std::uint8_t ep, void* data, std::uint32_t len)
{
    ::hephaestus::test::g_usb_host_bulk_calls.push_back({ep, len, true});
    if (!::hephaestus::test::g_usb_host_msc_stick)
    {
        return static_cast<std::int32_t>(len);
    }
    if (data == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    std::uint8_t* out = static_cast<std::uint8_t*>(data);
    if (g_phase == stick_phase::data_in)
    {
        const std::uint32_t n = len < static_cast<std::uint32_t>(g_data_in_buf.size())
                                    ? len
                                    : static_cast<std::uint32_t>(g_data_in_buf.size());
        std::memcpy(out, g_data_in_buf.data(), n);
        g_phase = stick_phase::csw;
        return static_cast<std::int32_t>(n);
    }
    if (g_phase == stick_phase::csw && len >= 13)
    {
        std::memset(out, 0, len);
        write_le32(out, 0x53425355u);
        write_le32(out + 4, g_tag);
        out[12] = 0;
        g_phase = stick_phase::cbw;
        return 13;
    }
    return ::hephaestus::hal::error::k_io;
}
} // namespace hal
} // namespace hephaestus
