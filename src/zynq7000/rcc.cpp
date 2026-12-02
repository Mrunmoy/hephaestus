// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 SLCR clock enables
//
// The Zynq PS uses SLCR (System Level Control Registers) instead of an RCC
// peripheral. Clock gating for AMBA peripherals is controlled through
// APER_CLK_CTRL at SLCR + 0x12C.

#include "hephaestus/hal/rcc.hpp"

#include "hephaestus/hal/irq_adapter.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
// SLCR base and registers
constexpr std::uint32_t k_slcr_base = 0xF8000000;
constexpr std::uint32_t k_slcr_unlock = 0x008;
constexpr std::uint32_t k_slcr_lock = 0x004;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0D;
constexpr std::uint32_t k_slcr_lock_key = 0x0000767B;

// AMBA Peripheral Clock Control
constexpr std::uint32_t k_aper_clk_ctrl = 0x12C;
// UART baud reference clock (UG585 UART_CLK_CTRL)
constexpr std::uint32_t k_uart_clk_ctrl = 0x154;

// APER_CLK_CTRL bit positions (per Zynq TRM, Table 25-10)
constexpr std::uint32_t k_uart0_clk_bit = 20; // Bit 20: UART0
constexpr std::uint32_t k_uart1_clk_bit = 21; // Bit 21: UART1
constexpr std::uint32_t k_gpio_clk_bit = 22;  // Bit 22: GPIO

constexpr std::uint32_t k_uart_clk_act0 = 1u << 0;
constexpr std::uint32_t k_uart_clk_act1 = 1u << 1;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void slcr_unlock()
{
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
}

// Interrupt guard for SLCR unlock + APER RMW (same contract as UART TX CS).
std::uint32_t disable_irq()
{
    return ::hephaestus::hal::irq_adapter_disable();
}

void restore_irq(std::uint32_t cookie)
{
    ::hephaestus::hal::irq_adapter_restore(cookie);
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── enable ───────────────────────────────────────────────────
void rcc_enable_gpio_clock(gpio_port /* port */)
{
    std::uint32_t saved = disable_irq();
    slcr_unlock();
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1U << k_gpio_clk_bit);
    restore_irq(saved);
}

void rcc_enable_uart_clock(uart_id id)
{
    std::uint32_t saved = disable_irq();
    slcr_unlock();
    switch (id)
    {
        case uart_id::uart0:
        case uart_id::usart1: // Map STM32 "primary serial" to Zynq UART0
            reg(k_slcr_base + k_aper_clk_ctrl) |= (1U << k_uart0_clk_bit);
            // Preserve DIVISOR/SRCSEL from FSBL/u-boot; force ref clock on.
            reg(k_slcr_base + k_uart_clk_ctrl) |= k_uart_clk_act0;
            break;
        default:
            reg(k_slcr_base + k_aper_clk_ctrl) |= (1U << k_uart1_clk_bit);
            reg(k_slcr_base + k_uart_clk_ctrl) |= k_uart_clk_act1;
            break;
    }
    restore_irq(saved);
}

// Zynq PS has SPI0/SPI1 on APER_CLK_CTRL but not used in current port
void rcc_enable_spi_clock(spi_id /* id */) {}

// Zynq PS has I2C0/I2C1 on APER_CLK_CTRL but not used in current port
void rcc_enable_i2c_clock(i2c_id /* id */) {}

// Zynq PS DMA (DMAC) clock is always on
void rcc_enable_dma_clock(dma_controller /* controller */) {}

// Zynq PS has no hardware RNG
void rcc_enable_rng_clock() {}

// Zynq PS has no dedicated CRC unit
void rcc_enable_crc_clock() {}

// XADC integration is not in current Zynq port.
void rcc_enable_adc_clock(adc_id /* id */) {}

// Zynq PS USB is always clocked
void rcc_enable_usb_fs_clock() {}

// ── disable ──────────────────────────────────────────────────
void rcc_disable_gpio_clock(gpio_port /* port */)
{
    std::uint32_t saved = disable_irq();
    slcr_unlock();
    reg(k_slcr_base + k_aper_clk_ctrl) &= ~(1U << k_gpio_clk_bit);
    restore_irq(saved);
}

void rcc_disable_uart_clock(uart_id id)
{
    std::uint32_t saved = disable_irq();
    slcr_unlock();
    switch (id)
    {
        case uart_id::uart0:
        case uart_id::usart1: reg(k_slcr_base + k_aper_clk_ctrl) &= ~(1U << k_uart0_clk_bit); break;
        default: reg(k_slcr_base + k_aper_clk_ctrl) &= ~(1U << k_uart1_clk_bit); break;
    }
    restore_irq(saved);
}

void rcc_disable_spi_clock(spi_id /* id */) {}

void rcc_disable_i2c_clock(i2c_id /* id */) {}

void rcc_disable_dma_clock(dma_controller /* controller */) {}

void rcc_disable_rng_clock() {}

void rcc_disable_crc_clock() {}

void rcc_disable_adc_clock(adc_id /* id */) {}

void rcc_disable_usb_fs_clock() {}

// ── reset ────────────────────────────────────────────────────
void rcc_reset_peripheral(std::uint32_t /* rstr_offset */, std::uint8_t /* bit_pos */) {}

} // namespace hal
} // namespace hephaestus
