// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS QSPI — Xilinx/U-Boot-aligned IO mode (auto-start, TXD0/TXD1).

#include "hephaestus/hal/qspi_flash.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_qspi_base = 0xE000D000u;
constexpr std::uint32_t k_cr = 0x00u;
constexpr std::uint32_t k_isr = 0x04u;
constexpr std::uint32_t k_idr = 0x0Cu;
constexpr std::uint32_t k_en = 0x14u;
constexpr std::uint32_t k_txd0 = 0x1Cu;
constexpr std::uint32_t k_rxd = 0x20u;
constexpr std::uint32_t k_tx_thres = 0x28u;
constexpr std::uint32_t k_rx_thres = 0x2Cu;
constexpr std::uint32_t k_txd1 = 0x80u;
constexpr std::uint32_t k_txd2 = 0x84u;
constexpr std::uint32_t k_txd3 = 0x88u;
constexpr std::uint32_t k_lqspi_cfg = 0xA0u;

// Config_reg bits (UG585 / xqspips_hw.h).
constexpr std::uint32_t k_cr_if_mode = 1u << 31;
constexpr std::uint32_t k_cr_hold_b = 1u << 19;
constexpr std::uint32_t k_cr_manual_cs = 1u << 14;            // SSFORCE
constexpr std::uint32_t k_cr_ss_mask = 0xFu << 10;            // SS[3:0], active-low
[[maybe_unused]] constexpr std::uint32_t k_cr_ss0 = 1u << 10; // CS0 bit within SS
constexpr std::uint32_t k_cr_fifo_width = 0x3u << 6;
constexpr std::uint32_t k_cr_baud_shift = 3;
constexpr std::uint32_t k_cr_mstr_en = 1u << 0;

constexpr std::uint32_t k_isr_tx_ow = 1u << 2;
constexpr std::uint32_t k_isr_rx_ne = 1u << 4;
constexpr std::uint32_t k_isr_all = 0x7Fu;

constexpr std::uint8_t k_cmd_rd_id = 0x9Fu;
constexpr std::uint8_t k_cmd_read = 0x03u;
constexpr std::uint8_t k_cmd_wren = 0x06u;
constexpr std::uint8_t k_cmd_rdsr = 0x05u;
constexpr std::uint8_t k_cmd_se = 0xD8u;
constexpr std::uint8_t k_cmd_pp = 0x02u;
constexpr std::uint8_t k_sr_wip = 0x01u;

constexpr std::uint32_t k_sector_size = 64u * 1024u;
constexpr std::uint32_t k_page_size = 256u;
constexpr std::uint32_t k_protected_end = 1u * 1024u * 1024u;

bool g_ready = false;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void busy_delay(int n)
{
    for (volatile int i = 0; i < n;)
    {
        i = i + 1;
    }
}

void configure_mio()
{
    // PYNQ-Z2 ps7_init MIO[1:6] = QSPI (L0_SEL), IO_Type=LVCMOS3.3.
    constexpr std::uint32_t k_slcr = 0xF8000000u;
    reg(k_slcr + 0x008u) = 0xDF0Du;
    reg(k_slcr + 0x704u) = 0x00001602u; // MIO1 CS, pull-up
    reg(k_slcr + 0x708u) = 0x00000602u; // MIO2 DQ0
    reg(k_slcr + 0x70Cu) = 0x00000602u; // MIO3 DQ1
    reg(k_slcr + 0x710u) = 0x00000602u; // MIO4 DQ2
    reg(k_slcr + 0x714u) = 0x00000602u; // MIO5 DQ3 / HOLD
    reg(k_slcr + 0x718u) = 0x00000602u; // MIO6 SCLK
}

void cs_assert()
{
    // Active-low SS field: clear CS0, keep SS[3:1] deselected (1).
    std::uint32_t cr = reg(k_qspi_base + k_cr);
    cr = (cr & ~k_cr_ss_mask) | (0xEu << 10);
    reg(k_qspi_base + k_cr) = cr;
}

void cs_release()
{
    reg(k_qspi_base + k_cr) |= k_cr_ss_mask;
}

bool wait_tx_empty(std::uint32_t spins)
{
    for (std::uint32_t i = 0; i < spins; ++i)
    {
        if ((reg(k_qspi_base + k_isr) & k_isr_tx_ow) != 0u)
        {
            return true;
        }
    }
    return false;
}

void drain_rx()
{
    while ((reg(k_qspi_base + k_isr) & k_isr_rx_ne) != 0u)
    {
        [[maybe_unused]] volatile std::uint32_t d = reg(k_qspi_base + k_rxd);
    }
}

// Auto-start: writing TXDx begins the shift once CS is asserted and EN=1.
// Always drain stale RX before the write so RXNE cannot return old data.
bool xfer_word(std::uint32_t tx_off, std::uint32_t data, std::uint32_t* rx_out)
{
    drain_rx();
    if (!wait_tx_empty(100000u))
    {
        return false;
    }
    reg(k_qspi_base + tx_off) = data;

    // Xilinx polled path: wait until TX complete or RX available.
    for (std::uint32_t i = 0; i < 1000000u; ++i)
    {
        const std::uint32_t isr = reg(k_qspi_base + k_isr);
        if ((isr & k_isr_tx_ow) != 0u || (isr & k_isr_rx_ne) != 0u)
        {
            break;
        }
    }

    for (std::uint32_t i = 0; i < 100000u; ++i)
    {
        if ((reg(k_qspi_base + k_isr) & k_isr_rx_ne) != 0u)
        {
            const std::uint32_t got = reg(k_qspi_base + k_rxd);
            if (rx_out != nullptr)
            {
                *rx_out = got;
            }
            return true;
        }
    }
    return false;
}

bool xfer_bytes(const std::uint8_t* tx, std::uint8_t* rx, std::uint32_t len)
{
    std::uint32_t off = 0;
    while (off < len)
    {
        const std::uint32_t rem = len - off;
        if (rem >= 4u)
        {
            std::uint32_t word = 0;
            if (tx != nullptr)
            {
                word = static_cast<std::uint32_t>(tx[off]) |
                       (static_cast<std::uint32_t>(tx[off + 1]) << 8) |
                       (static_cast<std::uint32_t>(tx[off + 2]) << 16) |
                       (static_cast<std::uint32_t>(tx[off + 3]) << 24);
            }
            else
            {
                word = 0xFFFFFFFFu;
            }
            std::uint32_t got = 0;
            if (!xfer_word(k_txd0, word, &got))
            {
                return false;
            }
            if (rx != nullptr)
            {
                rx[off] = static_cast<std::uint8_t>(got);
                rx[off + 1] = static_cast<std::uint8_t>(got >> 8);
                rx[off + 2] = static_cast<std::uint8_t>(got >> 16);
                rx[off + 3] = static_cast<std::uint8_t>(got >> 24);
            }
            off += 4u;
        }
        else
        {
            // TXD1/2/3: RX bytes are left-aligned (Xilinx ShiftReadData).
            std::uint32_t word = 0;
            for (std::uint32_t i = 0; i < rem; ++i)
            {
                const std::uint8_t b = (tx != nullptr) ? tx[off + i] : 0xFFu;
                word |= static_cast<std::uint32_t>(b) << (8u * i);
            }
            const std::uint32_t tx_reg = (rem == 1u) ? k_txd1 : (rem == 2u) ? k_txd2 : k_txd3;
            std::uint32_t got = 0;
            if (!xfer_word(tx_reg, word, &got))
            {
                return false;
            }
            if (rx != nullptr)
            {
                for (std::uint32_t i = 0; i < rem; ++i)
                {
                    const std::uint32_t shift = 8u * (4u - rem + i);
                    rx[off + i] = static_cast<std::uint8_t>(got >> shift);
                }
            }
            off += rem;
        }
    }
    return true;
}

bool wait_not_busy(std::uint32_t spins)
{
    for (std::uint32_t i = 0; i < spins; ++i)
    {
        // Pad to 4 bytes via TXD0 so RX lands little-endian without shift.
        const std::uint8_t tx[4] = {k_cmd_rdsr, 0xFFu, 0xFFu, 0xFFu};
        std::uint8_t rx[4] = {};
        cs_assert();
        const bool ok = xfer_bytes(tx, rx, 4);
        cs_release();
        if (!ok)
        {
            return false;
        }
        if ((rx[1] & k_sr_wip) == 0u)
        {
            return true;
        }
    }
    return false;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── commands ─────────────────────────────────────────────────
std::int32_t qspi_init()
{
    constexpr std::uint32_t k_slcr = 0xF8000000u;
    constexpr std::uint32_t k_qspi_clk_ctrl = 0x14Cu;
    constexpr std::uint32_t k_lqspi_rst_ctrl = 0x230u;

    configure_mio();

    reg(k_slcr + 0x008u) = 0xDF0Du;
    reg(k_slcr + 0x12Cu) |= (1u << 0); // APER LQSPI clock
    // IO PLL, divisor 5, CLKACT — matches PYNQ ps7_init (0x501).
    reg(k_slcr + k_qspi_clk_ctrl) = (5u << 8) | (1u << 0);

    // Ensure controller is out of SLCR reset (do not pulse reset here —
    // asserting LQSPI_RST while the APB is live has caused async aborts
    // on subsequent E000D000 accesses under JTAG reload).
    reg(k_slcr + k_lqspi_rst_ctrl) = 0u;
    busy_delay(10000);

    reg(k_qspi_base + k_en) = 0;
    reg(k_qspi_base + k_idr) = k_isr_all;
    reg(k_qspi_base + k_lqspi_cfg) = 0;

    reg(k_qspi_base + k_tx_thres) = 1;
    reg(k_qspi_base + k_rx_thres) = 1;
    drain_rx();

    // Xilinx Reset defaults: IFMODE | HOLD_B | manual CS | SS deselected |
    // 32-bit FIFO | master | auto-start (MANSTRTEN clear) | baud /16.
    const std::uint32_t cr = k_cr_if_mode | k_cr_hold_b | k_cr_manual_cs | k_cr_ss_mask |
                             k_cr_fifo_width | k_cr_mstr_en | (3u << k_cr_baud_shift);
    reg(k_qspi_base + k_cr) = cr;
    reg(k_qspi_base + k_en) = 1;

    for (std::uint32_t i = 0; i < 10000u; ++i)
    {
        if ((reg(k_qspi_base + k_isr) & k_isr_tx_ow) != 0u)
        {
            break;
        }
    }

    g_ready = true;
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t qspi_read_id(std::uint8_t id[3])
{
    if (!g_ready || id == nullptr)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    // Xilinx FlashInst: RDID uses TXD0 with 4-byte word.
    const std::uint8_t tx[4] = {k_cmd_rd_id, 0xFFu, 0xFFu, 0xFFu};
    std::uint8_t rx[4] = {};
    cs_assert();
    const bool ok = xfer_bytes(tx, rx, 4);
    cs_release();
    if (!ok)
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    id[0] = rx[1];
    id[1] = rx[2];
    id[2] = rx[3];
    if (id[0] == 0x00u || id[0] == 0xFFu)
    {
        return ::hephaestus::hal::error::k_io;
    }
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t qspi_read(std::uint32_t addr, void* buf, std::uint32_t len)
{
    if (!g_ready || buf == nullptr || len == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    std::uint8_t* out = static_cast<std::uint8_t*>(buf);
    // Header via TXD0, then payload (may use TXD0/TXD1..).
    std::uint8_t hdr_tx[4] = {k_cmd_read, static_cast<std::uint8_t>(addr >> 16),
                              static_cast<std::uint8_t>(addr >> 8),
                              static_cast<std::uint8_t>(addr)};
    std::uint8_t hdr_rx[4] = {};
    cs_assert();
    if (!xfer_bytes(hdr_tx, hdr_rx, 4))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    if (!xfer_bytes(nullptr, out, len))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    cs_release();
    return ::hephaestus::hal::error::k_ok;
}

std::int32_t qspi_erase_sector(std::uint32_t addr)
{
    if (!g_ready || (addr % k_sector_size) != 0u || addr < k_protected_end)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint8_t wren = k_cmd_wren;
    cs_assert();
    if (!xfer_bytes(&wren, nullptr, 1))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    cs_release();

    const std::uint8_t se[4] = {k_cmd_se, static_cast<std::uint8_t>(addr >> 16),
                                static_cast<std::uint8_t>(addr >> 8),
                                static_cast<std::uint8_t>(addr)};
    cs_assert();
    if (!xfer_bytes(se, nullptr, 4))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    cs_release();
    return wait_not_busy(5000000u) ? ::hephaestus::hal::error::k_ok
                                   : ::hephaestus::hal::error::k_timed_out;
}

std::int32_t qspi_program_page(std::uint32_t addr, const void* data, std::uint32_t len)
{
    if (!g_ready || data == nullptr || len == 0 || len > k_page_size || addr < k_protected_end ||
        ((addr % k_page_size) + len) > k_page_size)
    {
        return ::hephaestus::hal::error::k_invalid;
    }
    const std::uint8_t* in = static_cast<const std::uint8_t*>(data);

    const std::uint8_t wren = k_cmd_wren;
    cs_assert();
    if (!xfer_bytes(&wren, nullptr, 1))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    cs_release();

    const std::uint8_t hdr[4] = {k_cmd_pp, static_cast<std::uint8_t>(addr >> 16),
                                 static_cast<std::uint8_t>(addr >> 8),
                                 static_cast<std::uint8_t>(addr)};
    cs_assert();
    if (!xfer_bytes(hdr, nullptr, 4) || !xfer_bytes(in, nullptr, len))
    {
        cs_release();
        return ::hephaestus::hal::error::k_timed_out;
    }
    cs_release();
    return wait_not_busy(1000000u) ? ::hephaestus::hal::error::k_ok
                                   : ::hephaestus::hal::error::k_timed_out;
}
} // namespace hal
} // namespace hephaestus
