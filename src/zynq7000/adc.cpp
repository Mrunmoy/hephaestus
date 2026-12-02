// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 on-chip XADC via the PS XADCIF.
// UG585 Ch. 30 (programming), Table 6-20 (devcfg unlock after BootROM).
// A system reset clears UNLOCK. Writes to XADCIF are ignored until the key is written.

#include "hephaestus/hal/adc.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_xadc_if_base = 0xF8007100u;
constexpr std::uint32_t k_cfg = k_xadc_if_base + 0x00u;
constexpr std::uint32_t k_msts = k_xadc_if_base + 0x0Cu;
constexpr std::uint32_t k_cmd_fifo = k_xadc_if_base + 0x10u;
constexpr std::uint32_t k_rd_fifo = k_xadc_if_base + 0x14u;
constexpr std::uint32_t k_mctl = k_xadc_if_base + 0x18u;

// UG585 Table 6-20. Reset value is 0; BootROM writes the key. ps7_init does not.
constexpr std::uint32_t k_devcfg_ctrl = 0xF8007000u;
constexpr std::uint32_t k_devcfg_status = 0xF8007014u;
constexpr std::uint32_t k_devcfg_unlock = 0xF8007034u;
constexpr std::uint32_t k_devcfg_unlock_key = 0x757BDF0Du;

// UG585 Table 6-22. PROG_B bit 30: 0 holds the PL in reset. PCFG_INIT bit 4 means
// PL initialization is complete. MCTRL bit 8 is PL power.
constexpr std::uint32_t k_pl_prog_b = 1u << 30;
constexpr std::uint32_t k_pl_init = 1u << 4;

// UG585 30.4 startup example: ENABLE, REDGE, TCKRATE=DIV4, IGAP=0x14.
// 30.7.1: XADCIF clock is PCAP / TCKRATE, maximum 50 MHz. PCAP is nominally 200 MHz.
constexpr std::uint32_t k_cfg_startup = 0x80001114u;

// xadcps_hw.h: CFIFOE bit 10, DFIFOE bit 8. Empty when the bit is 1.
constexpr std::uint32_t k_msts_cfifo_empty = 1u << 10;
constexpr std::uint32_t k_msts_dfifo_empty = 1u << 8;
constexpr std::uint32_t k_mctl_reset = 1u << 4;

// UG585 30.4.3: read opcode is 0001b in CMDFIFO[29:26]. 30.7.2: DRP reset is 0x08030000.
constexpr std::uint32_t k_drp_read_op = 0x1u << 26;
constexpr std::uint32_t k_xadc_reset_cmd = 0x08030000u;

constexpr std::uint8_t k_max_logical_channel = 3u;
constexpr std::uint8_t k_drp_temp = 0x00u;
constexpr std::uint8_t k_drp_vccint = 0x01u;
constexpr std::uint8_t k_drp_vccaux = 0x02u;
constexpr std::uint8_t k_drp_vbram = 0x06u;
constexpr std::uint32_t k_init_timeout = 100000u;

bool g_ready = false;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint8_t channel_to_drp(std::uint8_t channel)
{
    switch (channel)
    {
        case 0: return k_drp_temp;
        case 1: return k_drp_vccint;
        case 2: return k_drp_vccaux;
        case 3: return k_drp_vbram;
        default: return 0xFFu;
    }
}

void wait_serial_frame()
{
    // One DRP frame is 32 XADCIF clocks. At the 50 MHz maximum that is under 1 us.
    // CFIFOE is already 1 while the FIFO is idle, so polling it once after the
    // write returns before the frame has shifted. UG585 30.7.1.
    for (volatile int i = 0; i < 4000;)
    {
        i = i + 1;
    }
}

bool wait_cmd_fifo_empty(std::uint32_t timeout_loops)
{
    wait_serial_frame();
    for (std::uint32_t i = 0; i < timeout_loops; ++i)
    {
        if ((reg(k_msts) & k_msts_cfifo_empty) != 0u)
        {
            return true;
        }
    }
    return false;
}

bool pl_ready()
{
    if ((reg(k_devcfg_status) & k_pl_init) != 0u)
    {
        return true;
    }

    // UG585 Table 6-22: 0 holds the PL in reset, which is where SRST + ps7_init
    // leaves Zed. The XADC hard block is in the PL, so a DRP read returns 0
    // until PROG_B is released and PCFG_INIT rises. Section 6.4.2 allows up to
    // 50 ms after power is already on.
    reg(k_devcfg_ctrl) = reg(k_devcfg_ctrl) | k_pl_prog_b;
    for (std::uint32_t i = 0; i < 2000000u; ++i)
    {
        if ((reg(k_devcfg_status) & k_pl_init) != 0u)
        {
            return true;
        }
    }

    reg(k_devcfg_ctrl) = reg(k_devcfg_ctrl) & ~k_pl_prog_b;
    for (volatile int i = 0; i < 1000;)
    {
        i = i + 1;
    }
    reg(k_devcfg_ctrl) = reg(k_devcfg_ctrl) | k_pl_prog_b;
    for (std::uint32_t i = 0; i < 2000000u; ++i)
    {
        if ((reg(k_devcfg_status) & k_pl_init) != 0u)
        {
            return true;
        }
    }
    return false;
}

void drain_rd_fifo()
{
    for (std::uint32_t i = 0; i < 16u; ++i)
    {
        if ((reg(k_msts) & k_msts_dfifo_empty) != 0u)
        {
            break;
        }
        [[maybe_unused]] volatile std::uint32_t discard = reg(k_rd_fifo);
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── init ─────────────────────────────────────────────────────
void adc_init(const adc_config& config)
{
    if (config.id != adc_id::adc1)
    {
        return;
    }

    // UG585 Table 6-20 / 30.4. A locked devcfg drops the CFG and MCTL writes below.
    reg(k_devcfg_unlock) = k_devcfg_unlock_key;
    if (!pl_ready())
    {
        g_ready = false;
        return;
    }

    // UG585 30.7.2: pulse the PS-XADC serial-channel reset. FIFOs are not cleared by it.
    reg(k_mctl) = k_mctl_reset;
    for (volatile int i = 0; i < 100;)
    {
        i = i + 1;
    }
    reg(k_mctl) = 0;

    reg(k_cfg) = k_cfg_startup;

    // UG585 30.4 step 2 and 30.7.2: reset the XADC hard macro (DRP address 0x03).
    reg(k_cmd_fifo) = k_xadc_reset_cmd;
    if (!wait_cmd_fifo_empty(k_init_timeout))
    {
        g_ready = false;
        return;
    }

    // UG585 30.4 step 3: flush both FIFOs with NOOPs. The last command stays a NOOP.
    for (std::uint32_t i = 0; i < 16u; ++i)
    {
        reg(k_cmd_fifo) = 0u;
    }
    if (!wait_cmd_fifo_empty(k_init_timeout))
    {
        g_ready = false;
        return;
    }
    drain_rd_fifo();

    // The DRP reset clears the measurement registers to 0. The default
    // sequencer needs one conversion before temp / VCCINT are non-zero.
    for (volatile int i = 0; i < 500000;)
    {
        i = i + 1;
    }

    g_ready = true;
}

void adc_dma_init(const adc_dma_config& /* config */) {}

void adc_dma_start(adc_id /* id */) {}

void adc_dma_stop(adc_id /* id */) {}

std::uint32_t adc_data_register(adc_id /* id */)
{
    return 0;
}

// ── read ─────────────────────────────────────────────────────
std::int32_t adc_read(adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                      std::uint32_t timeout_loops)
{
    if (!g_ready || id != adc_id::adc1 || out_value == nullptr || timeout_loops == 0 ||
        channel > k_max_logical_channel)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    const std::uint8_t drp = channel_to_drp(channel);
    if (drp == 0xFFu)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    drain_rd_fifo();

    // UG585 30.4.1: one read command, wait until CFIFOE, discard the dummy word,
    // then a NOOP pushes the real sample into the read FIFO.
    const std::uint32_t cmd = k_drp_read_op | (static_cast<std::uint32_t>(drp) << 16);
    reg(k_cmd_fifo) = cmd;
    if (!wait_cmd_fifo_empty(timeout_loops))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }
    [[maybe_unused]] volatile std::uint32_t discard = reg(k_rd_fifo);

    reg(k_cmd_fifo) = 0u;
    if (!wait_cmd_fifo_empty(timeout_loops))
    {
        return ::hephaestus::hal::error::k_timed_out;
    }

    const std::uint32_t raw = reg(k_rd_fifo);
    *out_value = static_cast<std::uint16_t>((raw >> 4) & 0x0FFFu);
    return ::hephaestus::hal::error::k_ok;
}
} // namespace hal
} // namespace hephaestus
