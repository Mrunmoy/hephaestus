// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB0 host (ChipIdea CI_HDCR, EHCI-compatible async schedule).
// PYNQ-Z2 Type-A port. Register-level; no Xilinx usbps library.
// Reference: UG585 Ch. 15, EHCI 1.0 QH/qTD, xusbps_hw.h offsets.

#include "hephaestus/hal/usb_host.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_usb0 = 0xE0002000u;
constexpr std::uint32_t k_slcr = 0xF8000000u;
constexpr std::uint32_t k_slcr_unlock = 0x008u;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0Du;
constexpr std::uint32_t k_aper_clk_ctrl = 0x12Cu;
constexpr std::uint32_t k_usb0_clk_bit = 3u;

constexpr std::uint32_t k_cmd = 0x140u;
constexpr std::uint32_t k_sts = 0x144u;
constexpr std::uint32_t k_intr = 0x148u;
constexpr std::uint32_t k_async_list = 0x158u;
constexpr std::uint32_t k_ulpi_view = 0x170u;
constexpr std::uint32_t k_port_sc = 0x184u;
constexpr std::uint32_t k_mode = 0x1A8u;

// PS GPIO (MIO46 = USB0_RESET_B on PYNQ-Z2 / ps7_init).
constexpr std::uint32_t k_gpio = 0xE000A000u;
constexpr std::uint32_t k_gpio_mask_data1_lsw = 0x008u;
constexpr std::uint32_t k_gpio_dir1 = 0x244u;
constexpr std::uint32_t k_gpio_oen1 = 0x248u;
constexpr std::uint32_t k_usb0_reset_bit = 1u << 14; // bank1 bit14 = MIO46

constexpr std::uint32_t k_ulpi_run = 1u << 30;
constexpr std::uint32_t k_ulpi_wake = 1u << 31;
constexpr std::uint32_t k_ulpi_rw = 1u << 29;

constexpr std::uint32_t k_slcr_usb_rst_ctrl = 0x210u;
constexpr std::uint32_t k_usb0_cpu_rst = 1u << 0;

constexpr std::uint32_t k_cmd_rs = 1u << 0;
constexpr std::uint32_t k_cmd_rst = 1u << 1;
constexpr std::uint32_t k_cmd_ase = 1u << 5;

[[maybe_unused]] constexpr std::uint32_t k_sts_aa = 1u << 5;
[[maybe_unused]] constexpr std::uint32_t k_sts_as = 1u << 14;
constexpr std::uint32_t k_sts_hch = 1u << 12;

constexpr std::uint32_t k_mode_host = 0x3u;

constexpr std::uint32_t k_port_ccs = 1u << 0;
constexpr std::uint32_t k_port_csc = 1u << 1;
constexpr std::uint32_t k_port_pe = 1u << 2;
constexpr std::uint32_t k_port_pec = 1u << 3;
constexpr std::uint32_t k_port_pr = 1u << 8;
constexpr std::uint32_t k_port_pp = 1u << 12;
constexpr std::uint32_t k_port_w1c = k_port_csc | k_port_pec | (1u << 5);

constexpr std::uint32_t k_td_terminate = 1u;
constexpr std::uint32_t k_qh_type_qh = 2u << 1;

constexpr std::uint32_t k_tok_active = 1u << 7;
constexpr std::uint32_t k_tok_halted = 1u << 6;
constexpr std::uint32_t k_tok_db_err = 1u << 5;
constexpr std::uint32_t k_tok_babble = 1u << 4;
constexpr std::uint32_t k_tok_xact = 1u << 3;
constexpr std::uint32_t k_tok_pid_setup = 2u << 8;
constexpr std::uint32_t k_tok_pid_in = 1u << 8;
constexpr std::uint32_t k_tok_pid_out = 0u << 8;
constexpr std::uint32_t k_tok_dt = 1u << 31;
constexpr std::uint32_t k_tok_ioc = 1u << 15;
constexpr std::uint32_t k_tok_cerr_shift = 10;

constexpr std::uint8_t k_req_get_descriptor = 6;
constexpr std::uint8_t k_req_set_address = 5;
constexpr std::uint8_t k_req_set_configuration = 9;
constexpr std::uint8_t k_desc_device = 1;
constexpr std::uint8_t k_desc_config = 2;
constexpr std::uint8_t k_msc_class = 8;
constexpr std::uint8_t k_msc_scsi = 6;
constexpr std::uint8_t k_msc_bot = 0x50;

struct alignas(32) qtd
{
    std::uint32_t next;
    std::uint32_t alt_next;
    std::uint32_t token;
    std::uint32_t buffer[5];
};

struct alignas(32) qh
{
    std::uint32_t horiz_link;
    std::uint32_t ep_chars;
    std::uint32_t ep_caps;
    std::uint32_t current_qtd;
    std::uint32_t next_qtd;
    std::uint32_t alt_next;
    std::uint32_t token;
    std::uint32_t buffer[5];
};

static_assert(sizeof(qtd) == 32, "qTD must be 32 bytes");
// QH payload is 48 bytes; alignas(32) may pad sizeof to 64 for arrays — use one instance.

alignas(32) qh g_qh{};
alignas(32) qtd g_qtds[8]{};
alignas(32) std::uint8_t g_setup_buf[8]{};
alignas(32) std::uint8_t g_ctrl_buf[256]{};

bool g_ready = false;
bool g_present = false;
std::uint8_t g_addr = 0;
std::uint16_t g_ep0_mps = 64;
std::uint8_t g_bulk_out_toggle = 0;
std::uint8_t g_bulk_in_toggle = 0;
std::uint32_t g_last_port_sc = 0;
std::uint32_t g_last_token = 0;
std::uint32_t g_ulpi_id = 0;
::hephaestus::hal::usb_host_msc_info g_msc{};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

volatile std::uint32_t& usb(std::uint32_t off)
{
    return reg(k_usb0 + off);
}

void dcache_clean(const void* addr, std::uint32_t size)
{
    std::uintptr_t start = reinterpret_cast<std::uintptr_t>(addr) & ~std::uintptr_t{31};
    const std::uintptr_t end = reinterpret_cast<std::uintptr_t>(addr) + size;
    for (std::uintptr_t p = start; p < end; p += 32)
    {
        __asm volatile("mcr p15, 0, %0, c7, c10, 1" ::"r"(p) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void dcache_invalidate(const void* addr, std::uint32_t size)
{
    std::uintptr_t start = reinterpret_cast<std::uintptr_t>(addr) & ~std::uintptr_t{31};
    const std::uintptr_t end = reinterpret_cast<std::uintptr_t>(addr) + size;
    for (std::uintptr_t p = start; p < end; p += 32)
    {
        __asm volatile("mcr p15, 0, %0, c7, c6, 1" ::"r"(p) : "memory");
    }
    __asm volatile("dsb" ::: "memory");
}

void delay_busy(std::uint32_t us_approx)
{
    // ~650 MHz; ~650 cycles/us; loop ~4 cycles.
    const std::uint32_t iters = us_approx * 160u + 1u;
    for (volatile std::uint32_t i = 0; i < iters;)
    {
        i = i + 1;
    }
}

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

void enable_usb0_clock()
{
    reg(k_slcr + k_slcr_unlock) = k_slcr_unlock_key;
    reg(k_slcr + k_aper_clk_ctrl) |= (1u << k_usb0_clk_bit);
    // Take USB0 out of SLCR AMBA/CPU reset if held.
    reg(k_slcr + k_slcr_usb_rst_ctrl) &= ~k_usb0_cpu_rst;
}

void pulse_usb0_phy_reset()
{
    // Active-low RESET_B on MIO46 (ps7_init USB0 RESET sequence).
    reg(k_gpio + k_gpio_dir1) |= k_usb0_reset_bit;
    reg(k_gpio + k_gpio_oen1) |= k_usb0_reset_bit;
    // MASK_DATA: mask bit=1 means "do not modify"; bit14 mask=0 (in 0xBFFF).
    reg(k_gpio + k_gpio_mask_data1_lsw) = 0xBFFF0000u; // assert reset (data bit14=0)
    delay_busy(2000);
    reg(k_gpio + k_gpio_mask_data1_lsw) = 0xBFFF4000u; // release reset (data bit14=1)
    delay_busy(20000);
}

bool ulpi_read(std::uint8_t addr, std::uint8_t* value)
{
    if (value == nullptr)
    {
        return false;
    }
    // Wake ULPI if in low-power; ignore timeout (already awake is fine).
    usb(k_ulpi_view) = k_ulpi_wake;
    if (!spin_until([]() -> bool { return (usb(k_ulpi_view) & k_ulpi_wake) == 0u; }, 5))
    {
        // Wake did not finish. A PHY that is already awake leaves the bit clear later.
    }

    usb(k_ulpi_view) = (static_cast<std::uint32_t>(addr) << 16) | k_ulpi_run;
    if (!spin_until([]() -> bool { return (usb(k_ulpi_view) & k_ulpi_run) == 0u; }, 20))
    {
        return false;
    }
    *value = static_cast<std::uint8_t>((usb(k_ulpi_view) >> 8) & 0xFFu);
    return true;
}

bool ulpi_write(std::uint8_t addr, std::uint8_t value)
{
    usb(k_ulpi_view) = k_ulpi_wake;
    if (!spin_until([]() -> bool { return (usb(k_ulpi_view) & k_ulpi_wake) == 0u; }, 5))
    {
        // Wake did not finish. A PHY that is already awake leaves the bit clear later.
    }

    usb(k_ulpi_view) = (static_cast<std::uint32_t>(addr) << 16) | k_ulpi_rw | k_ulpi_run |
                       static_cast<std::uint32_t>(value);
    return spin_until([]() -> bool { return (usb(k_ulpi_view) & k_ulpi_run) == 0u; }, 20);
}

void probe_ulpi_id()
{
    std::uint8_t id0 = 0;
    std::uint8_t id1 = 0;
    std::uint8_t id2 = 0;
    std::uint8_t id3 = 0;
    if (ulpi_read(0x00, &id0) && ulpi_read(0x01, &id1) && ulpi_read(0x02, &id2) &&
        ulpi_read(0x03, &id3))
    {
        g_ulpi_id = (static_cast<std::uint32_t>(id0) << 24) |
                    (static_cast<std::uint32_t>(id1) << 16) |
                    (static_cast<std::uint32_t>(id2) << 8) | id3;
    }
    else
    {
        g_ulpi_id = 0xFFFFFFFFu;
    }
}

void force_ulpi_vbus()
{
    // USB3320 ULPI OTG Control (0x0A): DrvVbus=bit5, DrvVbusExternal=bit6.
    std::uint8_t otg = 0;
    std::uint8_t fn = 0;
    if (ulpi_read(0x0A, &otg))
    {
        otg = static_cast<std::uint8_t>(otg | (1u << 5) | (1u << 6));
        if (!ulpi_write(0x0A, otg) || !ulpi_read(0x0A, &otg))
        {
            // VBUS drive did not read back. g_last_token keeps the value written.
        }
    }
    else if (!ulpi_write(0x0B, static_cast<std::uint8_t>((1u << 5) | (1u << 6))))
    {
        // The set-bit register did not accept DrvVbus.
    }
    // Function Control (0x04): SuspendM=1 (bit6) keeps PHY clocks running.
    if (ulpi_read(0x04, &fn))
    {
        fn = static_cast<std::uint8_t>(fn | (1u << 6));
        if (!ulpi_write(0x04, fn) || !ulpi_read(0x04, &fn))
        {
            // SuspendM did not read back. The clock may already be running.
        }
    }
    g_last_token = (static_cast<std::uint32_t>(fn) << 8) | otg;
}

std::int32_t controller_reset()
{
    usb(k_cmd) = k_cmd_rst;
    auto rst_clear = []() -> bool { return (usb(k_cmd) & k_cmd_rst) == 0u; };
    if (!spin_until(rst_clear, 100))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    return ::hephaestus::hal::error::k_ok;
}

void write_port_sc(std::uint32_t set_bits, std::uint32_t clear_bits)
{
    std::uint32_t v = usb(k_port_sc);
    v &= ~(k_port_w1c | clear_bits);
    v |= set_bits;
    usb(k_port_sc) = v;
    g_last_port_sc = usb(k_port_sc);
}

void clear_port_change()
{
    std::uint32_t v = usb(k_port_sc);
    usb(k_port_sc) = (v & ~k_port_w1c) | (v & k_port_w1c);
    g_last_port_sc = usb(k_port_sc);
}

void qtd_init(qtd* td, std::uint32_t pid, std::uint8_t* data, std::uint32_t len, bool dt)
{
    std::memset(td, 0, sizeof(*td));
    td->next = k_td_terminate;
    td->alt_next = k_td_terminate;
    std::uint32_t tok =
        k_tok_active | k_tok_ioc | pid | (3u << k_tok_cerr_shift) | ((len & 0x7FFFu) << 16);
    if (dt)
    {
        tok |= k_tok_dt;
    }
    td->token = tok;
    if (data != nullptr && len > 0u)
    {
        const std::uintptr_t pa = reinterpret_cast<std::uintptr_t>(data);
        td->buffer[0] = static_cast<std::uint32_t>(pa);
        // Cover up to 5 pages (EHCI); bring-up transfers stay within one page.
        for (std::uint32_t i = 1; i < 5; ++i)
        {
            const std::uintptr_t page = (pa & ~std::uintptr_t{0xFFFu}) + (i * 0x1000u);
            td->buffer[i] = static_cast<std::uint32_t>(page);
        }
        dcache_clean(data, len);
    }
}

void qh_prepare(std::uint8_t addr, std::uint8_t ep, std::uint16_t mps, bool eps_control)
{
    std::memset(&g_qh, 0, sizeof(g_qh));
    const std::uintptr_t qh_pa = reinterpret_cast<std::uintptr_t>(&g_qh);
    g_qh.horiz_link = static_cast<std::uint32_t>(qh_pa) | k_qh_type_qh;
    // ep_chars: RL=0, C=0, MaxPacket, H=1 (head), DTC=1 (from qTD), EPS=2 (HS) or 0 FS,
    // EP, I=0, ADDR
    std::uint32_t eps = 2u; // default HS; FS sticks still work with HS EPS on many PHYs
    if ((usb(k_port_sc) & (3u << 26)) == 0u)
    {
        eps = 0u; // full speed
    }
    std::uint32_t chars = (static_cast<std::uint32_t>(mps) << 16) | (1u << 15) | (1u << 14) |
                          (eps << 12) | (static_cast<std::uint32_t>(ep) << 8) |
                          static_cast<std::uint32_t>(addr);
    if (eps_control)
    {
        chars |= (1u << 27); // non-HS control (C)
    }
    g_qh.ep_chars = chars;
    g_qh.ep_caps = (1u << 30); // Mult = 1
    g_qh.next_qtd = k_td_terminate;
    g_qh.alt_next = k_td_terminate;
}

std::int32_t run_qtds(qtd* first, std::uint32_t count, std::uint32_t timeout_ms)
{
    for (std::uint32_t i = 0; i + 1u < count; ++i)
    {
        first[i].next = reinterpret_cast<std::uintptr_t>(&first[i + 1]);
    }
    first[count - 1u].next = k_td_terminate;

    g_qh.next_qtd = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(first));
    g_qh.token = 0;
    dcache_clean(&g_qh, sizeof(g_qh));
    for (std::uint32_t i = 0; i < count; ++i)
    {
        dcache_clean(&first[i], sizeof(qtd));
    }

    usb(k_async_list) = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&g_qh));
    usb(k_cmd) |= k_cmd_ase | k_cmd_rs;

    auto done = [&]() -> bool
    {
        dcache_invalidate(&first[count - 1u], sizeof(qtd));
        return (first[count - 1u].token & k_tok_active) == 0u;
    };
    if (!spin_until(done, timeout_ms))
    {
        g_last_token = first[count - 1u].token;
        return ::hephaestus::hal::error::k_timed_out;
    }

    for (std::uint32_t i = 0; i < count; ++i)
    {
        dcache_invalidate(&first[i], sizeof(qtd));
        g_last_token = first[i].token;
        if ((first[i].token & (k_tok_halted | k_tok_babble | k_tok_db_err | k_tok_xact)) != 0u)
        {
            return ::hephaestus::hal::error::k_io;
        }
        if ((first[i].token & k_tok_active) != 0u)
        {
            return ::hephaestus::hal::error::k_timed_out;
        }
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t control_xfer(const ::hephaestus::hal::usb_setup_packet& setup, void* data,
                          std::uint16_t len)
{
    g_setup_buf[0] = setup.bm_request_type;
    g_setup_buf[1] = setup.b_request;
    g_setup_buf[2] = static_cast<std::uint8_t>(setup.w_value);
    g_setup_buf[3] = static_cast<std::uint8_t>(setup.w_value >> 8);
    g_setup_buf[4] = static_cast<std::uint8_t>(setup.w_index);
    g_setup_buf[5] = static_cast<std::uint8_t>(setup.w_index >> 8);
    g_setup_buf[6] = static_cast<std::uint8_t>(setup.w_length);
    g_setup_buf[7] = static_cast<std::uint8_t>(setup.w_length >> 8);
    dcache_clean(g_setup_buf, sizeof(g_setup_buf));

    qh_prepare(g_addr, 0, g_ep0_mps, true);

    const bool data_in = (setup.bm_request_type & 0x80u) != 0;
    std::uint32_t n = 0;
    qtd_init(&g_qtds[n++], k_tok_pid_setup, g_setup_buf, 8, false);

    if (len != 0u && data != nullptr)
    {
        if (len > sizeof(g_ctrl_buf))
        {
            return ::hephaestus::hal::error::k_invalid;
        }
        if (!data_in)
        {
            std::memcpy(g_ctrl_buf, data, len);
        }
        qtd_init(&g_qtds[n++], data_in ? k_tok_pid_in : k_tok_pid_out, g_ctrl_buf, len, true);
    }

    // Status stage opposite direction of data (or IN if no data).
    const bool status_in = !(data_in && len != 0u);
    qtd_init(&g_qtds[n++], status_in ? k_tok_pid_in : k_tok_pid_out, nullptr, 0, true);

    const std::int32_t st = run_qtds(g_qtds, n, 2000);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    if (data_in && len != 0u && data != nullptr)
    {
        dcache_invalidate(g_ctrl_buf, len);
        std::memcpy(data, g_ctrl_buf, len);
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t bulk_xfer(std::uint8_t ep, bool in, std::uint8_t* data, std::uint32_t len,
                       std::uint8_t* toggle, std::uint16_t mps)
{
    if (len == 0u)
    {
        return ::hephaestus::hal::error::k_ok;
    }
    if (data == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    qh_prepare(g_addr, ep, mps, false);
    std::uint32_t offset = 0;
    while (offset < len)
    {
        const std::uint32_t rem = len - offset;
        const std::uint32_t chunk = rem > mps ? mps : rem;
        qtd_init(&g_qtds[0], in ? k_tok_pid_in : k_tok_pid_out, data + offset, chunk,
                 *toggle != 0u);
        const std::int32_t st = run_qtds(g_qtds, 1, 3000);
        if (st != ::hephaestus::hal::error::k_ok)
        {
            return st;
        }
        dcache_invalidate(&g_qtds[0], sizeof(qtd));
        const std::uint32_t left = (g_qtds[0].token >> 16) & 0x7FFFu;
        const std::uint32_t got = chunk - left;
        if (in)
        {
            dcache_invalidate(data + offset, got);
        }
        *toggle ^= 1u;
        offset += got;
        if (in && got < chunk)
        {
            break;
        }
    }
    return static_cast<std::int32_t>(offset);
}

bool parse_msc(const std::uint8_t* cfg, std::uint16_t total,
               ::hephaestus::hal::usb_host_msc_info* info)
{
    std::uint16_t i = 0;
    bool iface_ok = false;
    info->bulk_in_ep = 0;
    info->bulk_out_ep = 0;
    while (i + 2 <= total)
    {
        const std::uint8_t dlen = cfg[i];
        const std::uint8_t type = cfg[i + 1];
        if (dlen < 2 || i + dlen > total)
        {
            break;
        }
        if (type == 4 && dlen >= 9)
        {
            iface_ok =
                (cfg[i + 5] == k_msc_class && cfg[i + 6] == k_msc_scsi && cfg[i + 7] == k_msc_bot);
            info->interface = cfg[i + 2];
        }
        else if (type == 5 && dlen >= 7 && iface_ok)
        {
            const std::uint8_t ep_addr = cfg[i + 2];
            const std::uint8_t attr = cfg[i + 3];
            const std::uint16_t mps = static_cast<std::uint16_t>(cfg[i + 4]) |
                                      (static_cast<std::uint16_t>(cfg[i + 5]) << 8);
            if ((attr & 0x03u) == 0x02u)
            {
                if ((ep_addr & 0x80u) != 0)
                {
                    info->bulk_in_ep = ep_addr & 0x0Fu;
                    info->bulk_in_max_packet = mps;
                }
                else
                {
                    info->bulk_out_ep = ep_addr & 0x0Fu;
                    info->bulk_out_max_packet = mps;
                }
            }
        }
        i = static_cast<std::uint16_t>(i + dlen);
    }
    return info->bulk_in_ep != 0 && info->bulk_out_ep != 0;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── lifetime ─────────────────────────────────────────────────
std::int32_t usb_host_init()
{
    usb_host_stop();
    enable_usb0_clock();
    pulse_usb0_phy_reset();
    delay_busy(1000);

    std::int32_t st = controller_reset();
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }

    usb(k_mode) = k_mode_host;
    usb(k_intr) = 0;
    usb(k_sts) = 0xFFFFFFFFu;

    // Run the controller before port power so ULPI DRVVBUS can assert.
    qh_prepare(0, 0, 64, true);
    dcache_clean(&g_qh, sizeof(g_qh));
    usb(k_async_list) = static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&g_qh));
    usb(k_cmd) = k_cmd_rs | k_cmd_ase;
    delay_busy(1000);

    write_port_sc(k_port_pp, 0);
    force_ulpi_vbus();
    delay_busy(50000); // VBUS ramp + connect debounce

    probe_ulpi_id();

    g_ready = true;
    g_present = false;
    g_addr = 0;
    g_ep0_mps = 64;
    g_bulk_out_toggle = 0;
    g_bulk_in_toggle = 0;
    g_msc = {};
    g_last_port_sc = usb(k_port_sc);
    return ::hephaestus::hal::error::k_ok;
}

void usb_host_stop()
{
    if ((usb(k_cmd) & k_cmd_rs) != 0u)
    {
        usb(k_cmd) &= ~(k_cmd_rs | k_cmd_ase);
        auto halted = []() -> bool { return (usb(k_sts) & k_sts_hch) != 0u; };
        if (!spin_until(halted, 50))
        {
            // The host controller did not halt. Stop still clears the ready flag below.
        }
    }
    g_ready = false;
    g_present = false;
}

std::int32_t usb_host_wait_device(std::uint32_t timeout_ms)
{
    if (!g_ready)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    auto connected = []() -> bool { return (usb(k_port_sc) & k_port_ccs) != 0u; };
    if (!spin_until(connected, timeout_ms == 0u ? 1u : timeout_ms))
    {
        g_last_port_sc = usb(k_port_sc);
        return ::hephaestus::hal::error::k_timed_out;
    }

    clear_port_change();
    write_port_sc(k_port_pr, 0);
    delay_busy(50000); // >= 50 ms reset
    write_port_sc(0, k_port_pr);
    delay_busy(10000);

    auto enabled = []() -> bool { return (usb(k_port_sc) & k_port_pe) != 0u; };
    if (!spin_until(enabled, 1000))
    {
        // Some full-speed paths set PE after CSC clear; try once more.
        clear_port_change();
        if ((usb(k_port_sc) & k_port_ccs) == 0u)
        {
            return ::hephaestus::hal::error::k_io;
        }
    }

    g_present = true;
    g_last_port_sc = usb(k_port_sc);
    g_addr = 0;
    g_ep0_mps = 64;
    return ::hephaestus::hal::error::k_ok;
}

bool usb_host_device_present()
{
    if (!g_ready)
    {
        return false;
    }
    g_present = (usb(k_port_sc) & k_port_ccs) != 0u;
    return g_present;
}

// ── enumerate ────────────────────────────────────────────────
std::int32_t usb_host_enumerate_msc(usb_host_msc_info* info)
{
    if (info == nullptr || !g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    std::uint8_t dev_desc[18] = {};
    usb_setup_packet get_dev{};
    get_dev.bm_request_type = 0x80;
    get_dev.b_request = k_req_get_descriptor;
    get_dev.w_value = static_cast<std::uint16_t>(k_desc_device << 8);
    get_dev.w_index = 0;
    get_dev.w_length = 8;
    std::int32_t st = control_xfer(get_dev, dev_desc, 8);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    g_ep0_mps = dev_desc[7] != 0 ? dev_desc[7] : 64;

    get_dev.w_length = 18;
    st = control_xfer(get_dev, dev_desc, 18);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }

    constexpr std::uint8_t k_new_addr = 1;
    usb_setup_packet set_addr{};
    set_addr.bm_request_type = 0x00;
    set_addr.b_request = k_req_set_address;
    set_addr.w_value = k_new_addr;
    st = control_xfer(set_addr, nullptr, 0);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    delay_busy(2000);
    g_addr = k_new_addr;

    std::uint8_t cfg_hdr[9] = {};
    usb_setup_packet get_cfg{};
    get_cfg.bm_request_type = 0x80;
    get_cfg.b_request = k_req_get_descriptor;
    get_cfg.w_value = static_cast<std::uint16_t>(k_desc_config << 8);
    get_cfg.w_length = 9;
    st = control_xfer(get_cfg, cfg_hdr, 9);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    const std::uint16_t total =
        static_cast<std::uint16_t>(cfg_hdr[2]) | (static_cast<std::uint16_t>(cfg_hdr[3]) << 8);
    if (total < 9 || total > sizeof(g_ctrl_buf))
    {
        return ::hephaestus::hal::error::k_io;
    }
    get_cfg.w_length = total;
    st = control_xfer(get_cfg, g_ctrl_buf, total);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }
    if (!parse_msc(g_ctrl_buf, total, info))
    {
        return ::hephaestus::hal::error::k_io;
    }

    usb_setup_packet set_cfg{};
    set_cfg.bm_request_type = 0x00;
    set_cfg.b_request = k_req_set_configuration;
    set_cfg.w_value = cfg_hdr[5];
    st = control_xfer(set_cfg, nullptr, 0);
    if (st != ::hephaestus::hal::error::k_ok)
    {
        return st;
    }

    info->address = g_addr;
    info->configuration = cfg_hdr[5];
    info->ep0_max_packet = g_ep0_mps;
    g_msc = *info;
    g_bulk_out_toggle = 0;
    g_bulk_in_toggle = 0;
    return ::hephaestus::hal::error::k_ok;
}

// ── transfer ─────────────────────────────────────────────────
std::int32_t usb_host_control(const usb_setup_packet& setup, void* data, std::uint16_t len)
{
    if (!g_ready || !g_present)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return control_xfer(setup, data, len);
}

std::int32_t usb_host_bulk_out(std::uint8_t ep, const void* data, std::uint32_t len)
{
    if (!g_ready || !g_present || data == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return bulk_xfer(ep, false, const_cast<std::uint8_t*>(static_cast<const std::uint8_t*>(data)),
                     len, &g_bulk_out_toggle,
                     g_msc.bulk_out_max_packet != 0 ? g_msc.bulk_out_max_packet : 64);
}

std::int32_t usb_host_bulk_in(std::uint8_t ep, void* data, std::uint32_t len)
{
    if (!g_ready || !g_present || data == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    return bulk_xfer(ep, true, static_cast<std::uint8_t*>(data), len, &g_bulk_in_toggle,
                     g_msc.bulk_in_max_packet != 0 ? g_msc.bulk_in_max_packet : 64);
}

// ── debug ────────────────────────────────────────────────────
std::uint32_t usb_host_debug_hprt()
{
    return usb(k_port_sc);
}

std::uint32_t usb_host_debug_hcint(std::uint8_t)
{
    return g_last_token;
}

std::uint32_t usb_host_debug_hfnum()
{
    // Bring-up: ULPI VID/PID dword (id0..id3) or 0xFFFFFFFF if viewport failed.
    return g_ulpi_id;
}

} // namespace hal
} // namespace hephaestus
