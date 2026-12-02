// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 Cadence SPI — master async IRQ + slave RX IRQ. UG585 Ch. 17.

#include "hephaestus/hal/spi.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"

#include <cstddef>
#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_spi0_base = 0xE0006000u;
constexpr std::uint32_t k_spi1_base = 0xE0007000u;
constexpr std::uint32_t k_slcr_base = 0xF8000000u;
constexpr std::uint32_t k_aper_clk_ctrl = 0x12Cu;
// UG585 25.6.3 / Table 25-5: SPI_CLK_CTRL follows UART_CLK_CTRL (0x154).
// CLKACT0/CLKACT1 are bits 0 and 1, same model as the UART ref clock.
constexpr std::uint32_t k_spi_clk_ctrl = 0x158u;
constexpr std::uint32_t k_spi_rst_ctrl = 0x21Cu;
constexpr std::uint32_t k_spi_clk_divisor_shift = 8u;
constexpr std::uint32_t k_spi_clk_divisor_mask = 0x3Fu << k_spi_clk_divisor_shift;
constexpr std::uint32_t k_slcr_unlock = 0x008u;
constexpr std::uint32_t k_slcr_unlock_key = 0xDF0Du;
constexpr std::uint32_t k_spi0_clk_bit = 14u;
constexpr std::uint32_t k_spi1_clk_bit = 15u;

constexpr std::uint32_t k_config = 0x00u;
constexpr std::uint32_t k_intr_status = 0x04u;
constexpr std::uint32_t k_en = 0x14u;
constexpr std::uint32_t k_delay = 0x18u;
constexpr std::uint32_t k_tx_data = 0x1Cu;
constexpr std::uint32_t k_rx_data = 0x20u;
constexpr std::uint32_t k_tx_thres = 0x28u;
constexpr std::uint32_t k_rx_thres = 0x2Cu;

// CR bits (UG585 Table 17-4):
// 0 MODE_SEL (1=master), 1 CLK_POL, 2 CLK_PH, [5:3] BAUD_RATE_DIV,
// [13:10] CS, 14 Manual_CS, 15 Man_start_en, 16 Man_start_com
constexpr std::uint32_t k_cfg_mode_sel = 1u << 0;
constexpr std::uint32_t k_cfg_cpol = 1u << 1;
constexpr std::uint32_t k_cfg_cpha = 1u << 2;
constexpr std::uint32_t k_cfg_baud_shift = 3;
constexpr std::uint32_t k_cfg_cs_shift = 10;
constexpr std::uint32_t k_cfg_manual_cs = 1u << 14;
constexpr std::uint32_t k_cfg_man_start_en = 1u << 15;
constexpr std::uint32_t k_cfg_man_start = 1u << 16;

// UG585 Table 17-5: IER @0x08 write-1-to-enable, IDR @0x0C write-1-to-disable,
// IMR @0x10 (1=masked). Swapping IER/IDR leaves TXNF unmasked → IRQ storm.
constexpr std::uint32_t k_intr_en = 0x08u;                    // IER
constexpr std::uint32_t k_intr_dis = 0x0Cu;                   // IDR
[[maybe_unused]] constexpr std::uint32_t k_intr_mask = 0x10u; // IMR

constexpr std::uint32_t k_isr_tx_nf = 1u << 2;
constexpr std::uint32_t k_isr_rx_ne = 1u << 4;

constexpr std::uint32_t k_spi0_gic_id = 58u; // SPI 26
constexpr std::uint32_t k_spi1_gic_id = 81u; // SPI 49

bool g_ready[2] = {false, false};

struct async_state
{
    const std::uint8_t* tx = nullptr;
    std::uint8_t* rx = nullptr;
    std::size_t len = 0;
    std::size_t idx = 0;
    ::hephaestus::hal::spi_callback_fn cb = nullptr;
    void* arg = nullptr;
    bool active = false;
};
async_state g_async[2]{};

struct slave_state
{
    ::hephaestus::hal::spi_slave_rx_callback_fn rx_cb = nullptr;
    void* arg = nullptr;
    bool active = false;
    std::uint8_t tx_byte = 0xFFu;
};
slave_state g_slave[2]{};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

int instance_of(::hephaestus::hal::spi_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::spi_id::spi1: return 0;
        case ::hephaestus::hal::spi_id::spi2: return 1;
        default: return -1;
    }
}

std::uint32_t base_of(int inst)
{
    return (inst == 0) ? k_spi0_base : k_spi1_base;
}

void release_pl_from_reset()
{
    // UG585 Table 17-6: EMIO SS0 defaults to 1. After SRST, PCFG_PROG_B
    // is clear and the PL drives that input low, so the master waits
    // (UG585 17.5.4) even when software selects SS1. Same PROG_B release
    // as the XADC driver.
    constexpr std::uint32_t k_devcfg_ctrl = 0xF8007000u;
    constexpr std::uint32_t k_devcfg_status = 0xF8007014u;
    constexpr std::uint32_t k_devcfg_unlock = 0xF8007034u;
    constexpr std::uint32_t k_devcfg_unlock_key = 0x757BDF0Du;
    constexpr std::uint32_t k_pl_prog_b = 1u << 30;
    constexpr std::uint32_t k_pl_init = 1u << 4;

    reg(k_devcfg_unlock) = k_devcfg_unlock_key;
    if ((reg(k_devcfg_status) & k_pl_init) != 0u)
    {
        return;
    }
    reg(k_devcfg_ctrl) = reg(k_devcfg_ctrl) | k_pl_prog_b;
    for (std::uint32_t i = 0; i < 2000000u; ++i)
    {
        if ((reg(k_devcfg_status) & k_pl_init) != 0u)
        {
            return;
        }
    }
}

// UG585 Table 17-5: SPI0 SS0 can only land on MIO 18, 30, or 42. On the
// ZedBoard those pins are Ethernet, USB, and SD. After SRST the signal
// stays on EMIO and reads low, so the master never starts (UG585 17.5.4).
// Borrow MIO 18 for the transfer and restore the previous mux after.
constexpr std::uint32_t k_spi0_ss0_pin = 0xF8000748u;
constexpr std::uint32_t k_spi0_ss0_mux = 0x000032A0u;
std::uint32_t g_spi0_ss0_saved = 0;
bool g_spi0_ss0_borrowed = false;

void borrow_spi0_ss0()
{
    if (g_spi0_ss0_borrowed)
    {
        return;
    }
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    g_spi0_ss0_saved = reg(k_spi0_ss0_pin);
    reg(k_spi0_ss0_pin) = k_spi0_ss0_mux;
    g_spi0_ss0_borrowed = true;
}

void restore_spi0_ss0()
{
    if (!g_spi0_ss0_borrowed)
    {
        return;
    }
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    reg(k_spi0_ss0_pin) = g_spi0_ss0_saved;
    g_spi0_ss0_borrowed = false;
}

void enable_clock(int inst)
{
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    release_pl_from_reset();
    const std::uint32_t bit = (inst == 0) ? k_spi0_clk_bit : k_spi1_clk_bit;
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1u << bit);

    // APER only gates the register bus. The shifter uses SPI_CLK_CTRL.
    // UG585 17.4.2: SPI_Ref_Clk must be faster than CPU_1x. ZedBoard
    // CPU_1x is about 111 MHz. A reset divisor of 63 leaves the ref near
    // 16 MHz. IO PLL is 1000 MHz; divisor 8 is 125 MHz. Program it with
    // the clock off, then enable CLKACT (UG585 25.10.1).
    std::uint32_t clk = reg(k_slcr_base + k_spi_clk_ctrl);
    const std::uint32_t div = (clk & k_spi_clk_divisor_mask) >> k_spi_clk_divisor_shift;
    if (div == 0u || div > 8u)
    {
        clk = (clk & ~k_spi_clk_divisor_mask) & ~3u;
        clk |= (8u << k_spi_clk_divisor_shift);
        reg(k_slcr_base + k_spi_clk_ctrl) = clk;
    }
    clk |= (inst == 0) ? 1u : 2u;
    reg(k_slcr_base + k_spi_clk_ctrl) = clk;

    // UG585 SPI_RST_CTRL: bit 0 SPI0_CPU1X, bit 1 SPI1_CPU1X,
    // bit 2 SPI0_REF, bit 3 SPI1_REF. Chapter 17.4.1 pulses both
    // fields for the instance being started.
    const std::uint32_t rst_mask = (inst == 0) ? 0x5u : 0xAu;
    reg(k_slcr_base + k_spi_rst_ctrl) = reg(k_slcr_base + k_spi_rst_ctrl) | rst_mask;
    for (volatile std::uint32_t i = 0; i < 1000u;)
    {
        i = i + 1;
    }
    reg(k_slcr_base + k_spi_rst_ctrl) = reg(k_slcr_base + k_spi_rst_ctrl) & ~rst_mask;
}

bool wait_isr(std::uint32_t base, std::uint32_t mask, std::uint32_t spins)
{
    for (std::uint32_t i = 0; i < spins; ++i)
    {
        if ((reg(base + k_intr_status) & mask) != 0u)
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
// ── transfer ─────────────────────────────────────────────────
void spi_init(const spi_config& config)
{
    const int inst = instance_of(config.id);
    if (inst < 0)
    {
        return;
    }

    enable_clock(inst);
    const std::uint32_t base = base_of(inst);

    reg(base + k_en) = 0;

    std::uint32_t cfg = 0;
    if (config.master)
    {
        cfg = k_cfg_mode_sel | k_cfg_manual_cs | k_cfg_man_start_en;
        cfg |= (0xFu << k_cfg_cs_shift);
    }
    if (config.mode == spi_mode::mode1 || config.mode == spi_mode::mode3)
    {
        cfg |= k_cfg_cpha;
    }
    if (config.mode == spi_mode::mode2 || config.mode == spi_mode::mode3)
    {
        cfg |= k_cfg_cpol;
    }
    cfg |= (static_cast<std::uint32_t>(config.prescaler) & 0x7u) << k_cfg_baud_shift;

    reg(base + k_config) = cfg;
    reg(base + k_tx_thres) = 1;
    reg(base + k_rx_thres) = 1;
    reg(base + k_delay) = 0;
    reg(base + k_intr_status) = reg(base + k_intr_status);
    // Master: enable now. Slave: defer EN until spi_slave_rx_interrupt_enable.
    if (config.master)
    {
        reg(base + k_en) = 1;
    }
    g_ready[inst] = true;
}

void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data, std::size_t length)
{
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst] || length == 0)
    {
        return;
    }

    const std::uint32_t base = base_of(inst);
    if (inst == 0)
    {
        borrow_spi0_ss0();
    }
    std::uint32_t cfg = reg(base + k_config);
    // UG585 17.5.4: the master snoops SS0 and will not start while that
    // line is low. Select SS1 (0xD) so the borrowed SS0 pin stays high.
    cfg = (cfg & ~(0xFu << k_cfg_cs_shift)) | (0xDu << k_cfg_cs_shift);
    reg(base + k_config) = cfg;
    reg(base + k_en) = 0;
    reg(base + k_en) = 1;

    for (std::size_t i = 0; i < length; ++i)
    {
        const std::uint8_t tx = (tx_data != nullptr) ? tx_data[i] : 0xFFu;
        if (!wait_isr(base, k_isr_tx_nf, 100000u))
        {
            break;
        }
        reg(base + k_tx_data) = tx;
        reg(base + k_config) = reg(base + k_config) | k_cfg_man_start;
        if (!wait_isr(base, k_isr_rx_ne, 100000u))
        {
            break;
        }
        const std::uint8_t rx = static_cast<std::uint8_t>(reg(base + k_rx_data));
        if (rx_data != nullptr)
        {
            rx_data[i] = rx;
        }
    }

    cfg = reg(base + k_config);
    cfg |= (0xFu << k_cfg_cs_shift);
    reg(base + k_config) = cfg;
    if (inst == 0)
    {
        restore_spi0_ss0();
    }
}

std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte)
{
    std::uint8_t rx = 0;
    spi_transfer(id, &tx_byte, &rx, 1);
    return rx;
}

void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg)
{
    if (length == 0)
    {
        return;
    }
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst])
    {
        if (callback != nullptr)
        {
            callback(arg);
        }
        return;
    }
    async_state& a = g_async[inst];
    a.tx = tx_data;
    a.rx = rx_data;
    a.len = length;
    a.idx = 0;
    a.cb = callback;
    a.arg = arg;
    a.active = true;

    const std::uint32_t base = base_of(inst);
    if (inst == 0)
    {
        borrow_spi0_ss0();
    }
    // UG585 17.2.1: Man_start_en = 1, then Man_start_com starts the bytes
    // already in the TxFIFO. Man_start_com is ignored when Man_start_en is 0.
    std::uint32_t cfg = reg(base + k_config);
    cfg |= k_cfg_man_start_en;
    // UG585 17.5.4: the master snoops SS0 and will not start while that
    // line is low. Select SS1 (0xD) so SS0 stays deasserted.
    cfg = (cfg & ~(0xFu << k_cfg_cs_shift)) | (0xDu << k_cfg_cs_shift);
    reg(base + k_config) = cfg;
    reg(base + k_en) = 0;
    reg(base + k_en) = 1;

    reg(base + k_intr_dis) = 0x7Fu;
    // Keep SPI IRQ masked at the GIC for now: on PYNQ, SPI0 lands in GIC
    // Group0 (FIQ) by default and our FIQ stub does not EOI — enabling the
    // line storms. Completion is driven by spi_irq_handler_by_gic_id from the
    // caller (thread pump) or a future Group1/FIQ EOI fix.
    reg(base + k_intr_en) = k_isr_rx_ne;

    // TX_FIFO_not_full can read 0 after the init W1C even when the FIFO
    // is empty. The first byte is written here, before any refill.
    if (a.idx < a.len)
    {
        const std::uint8_t b = (a.tx != nullptr) ? a.tx[a.idx] : 0xFFu;
        reg(base + k_tx_data) = b;
        reg(base + k_config) = reg(base + k_config) | k_cfg_man_start;
    }
}

// ── dma ──────────────────────────────────────────────────────
std::int32_t spi_transfer_dma(spi_id /* id */, const std::uint8_t* /* tx_data */,
                              std::uint8_t* /* rx_data */, std::size_t /* length */,
                              std::uint32_t /* timeout_loops */)
{
    return ::hephaestus::hal::error::k_no_sys;
}

// ── slave ────────────────────────────────────────────────────
void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg)
{
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst])
    {
        return;
    }
    slave_state& slave = g_slave[inst];
    slave.rx_cb = callback;
    slave.arg = arg;
    slave.active = true;

    const std::uint32_t base = base_of(inst);
    // Clear master-only bits if still set; ensure peripheral enabled.
    std::uint32_t cfg = reg(base + k_config);
    cfg &= ~(k_cfg_mode_sel | k_cfg_manual_cs | k_cfg_man_start_en);
    reg(base + k_config) = cfg;
    reg(base + k_tx_data) = slave.tx_byte;
    reg(base + k_intr_dis) = 0x7Fu;
    reg(base + k_intr_en) = k_isr_rx_ne;
    reg(base + k_en) = 1;
    ::hephaestus::hal::irq_adapter_line_enable((inst == 0) ? k_spi0_gic_id : k_spi1_gic_id, 0xA0u);
}

void spi_slave_rx_interrupt_disable(spi_id id)
{
    const int inst = instance_of(id);
    if (inst < 0)
    {
        return;
    }
    const std::uint32_t base = base_of(inst);
    reg(base + k_intr_dis) = 0x7Fu;
    ::hephaestus::hal::irq_adapter_line_disable((inst == 0) ? k_spi0_gic_id : k_spi1_gic_id);
    g_slave[inst].active = false;
    g_slave[inst].rx_cb = nullptr;
    g_slave[inst].arg = nullptr;
}

void spi_slave_set_tx_byte(spi_id id, std::uint8_t value)
{
    const int inst = instance_of(id);
    if (inst < 0)
    {
        return;
    }
    g_slave[inst].tx_byte = value;
    if (g_ready[inst])
    {
        reg(base_of(inst) + k_tx_data) = value;
    }
}
// ── isr ──────────────────────────────────────────────────────
bool spi_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    int inst = -1;
    if (gic_id == k_spi0_gic_id)
    {
        inst = 0;
    }
    else if (gic_id == k_spi1_gic_id)
    {
        inst = 1;
    }
    else
    {
        return false;
    }
    const std::uint32_t base = base_of(inst);
    const std::uint32_t isr = reg(base + k_intr_status);

    slave_state& slave = g_slave[inst];
    if (slave.active && (isr & k_isr_rx_ne) != 0u)
    {
        while ((reg(base + k_intr_status) & k_isr_rx_ne) != 0u)
        {
            const std::uint8_t rx = static_cast<std::uint8_t>(reg(base + k_rx_data));
            if (slave.rx_cb != nullptr)
            {
                slave.rx_cb(slave.arg, rx);
            }
        }
        reg(base + k_intr_status) = isr; // W1C remaining bits
        reg(base + k_tx_data) = slave.tx_byte;
        return true;
    }

    async_state& a = g_async[inst];
    if (!a.active)
    {
        // Idle: drop all sources so a level line cannot storm the GIC.
        reg(base + k_intr_dis) = 0x7Fu;
        if (isr != 0u)
        {
            reg(base + k_intr_status) = isr;
        }
        while ((reg(base + k_intr_status) & k_isr_rx_ne) != 0u)
        {
            [[maybe_unused]] volatile std::uint32_t discard = reg(base + k_rx_data);
        }
        return false;
    }

    // Cadence SPI is full-duplex: one RX byte completes one shifted frame.
    // Only push the next TX after consuming RX — never on TXOW alone (the
    // starter kick already placed byte 0; a TXOW-only refill would duplicate it).
    [[maybe_unused]] std::uint32_t drained = 0u;
    while (a.idx < a.len && (reg(base + k_intr_status) & k_isr_rx_ne) != 0u)
    {
        const std::uint8_t rx = static_cast<std::uint8_t>(reg(base + k_rx_data));
        if (a.rx != nullptr)
        {
            a.rx[a.idx] = rx;
        }
        ++a.idx;
        ++drained;
        if (a.idx < a.len && (reg(base + k_intr_status) & k_isr_tx_nf) != 0u)
        {
            const std::uint8_t b = (a.tx != nullptr) ? a.tx[a.idx] : 0xFFu;
            reg(base + k_tx_data) = b;
            reg(base + k_config) = reg(base + k_config) | k_cfg_man_start;
        }
    }
    // W1C sticky bits; RXNE is level and clears by FIFO read.
    if (isr != 0u)
    {
        reg(base + k_intr_status) = isr;
    }
    if (a.idx >= a.len)
    {
        a.active = false;
        reg(base + k_intr_dis) = 0x7Fu;
        while ((reg(base + k_intr_status) & k_isr_rx_ne) != 0u)
        {
            [[maybe_unused]] volatile std::uint32_t discard = reg(base + k_rx_data);
        }
        std::uint32_t cfg = reg(base + k_config);
        cfg |= (0xFu << k_cfg_cs_shift);
        cfg |= k_cfg_man_start_en;
        reg(base + k_config) = cfg;
        if (inst == 0)
        {
            restore_spi0_ss0();
        }
        ::hephaestus::hal::irq_adapter_line_disable((inst == 0) ? k_spi0_gic_id : k_spi1_gic_id);
        if (a.cb != nullptr)
        {
            a.cb(a.arg);
        }
    }
    return true;
}

} // namespace hal
} // namespace hephaestus
