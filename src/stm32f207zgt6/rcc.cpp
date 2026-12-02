// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_rcc_base = 0x40023800;
constexpr std::uint32_t k_rcc_ahb1enr = 0x30;
constexpr std::uint32_t k_rcc_ahb2enr = 0x34;
constexpr std::uint32_t k_rcc_apb1enr = 0x40;
constexpr std::uint32_t k_rcc_apb2enr = 0x44;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

// Interrupt guard: save PRIMASK and disable IRQs
std::uint32_t disable_irq()
{
    std::uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

void restore_irq(std::uint32_t primask)
{
    __asm volatile("msr primask, %0" ::"r"(primask) : "memory");
}
} // namespace

namespace hephaestus
{
namespace hal
{
void rcc_enable_gpio_clock(gpio_port port)
{
    // GPIO clocks are on AHB1, bits 0..8 for GPIOA..GPIOI
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb1enr) |= (1U << static_cast<std::uint8_t>(port));
    restore_irq(saved);
}

void rcc_enable_uart_clock(uart_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case uart_id::usart1: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 4); break;
        case uart_id::usart2: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 17); break;
        case uart_id::usart3: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 18); break;
        case uart_id::uart4: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 19); break;
        case uart_id::uart5: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 20); break;
        case uart_id::usart6: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 5); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_disable_gpio_clock(gpio_port port)
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb1enr) &= ~(1U << static_cast<std::uint8_t>(port));
    restore_irq(saved);
}

void rcc_disable_uart_clock(uart_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case uart_id::usart1: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 4); break;
        case uart_id::usart2: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 17); break;
        case uart_id::usart3: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 18); break;
        case uart_id::uart4: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 19); break;
        case uart_id::uart5: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 20); break;
        case uart_id::usart6: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 5); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_spi_clock(spi_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case spi_id::spi1: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 12); break;
        case spi_id::spi2: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 14); break;
        case spi_id::spi3: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 15); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_disable_spi_clock(spi_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case spi_id::spi1: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 12); break;
        case spi_id::spi2: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 14); break;
        case spi_id::spi3: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 15); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_i2c_clock(i2c_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case i2c_id::i2c1: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 21); break;
        case i2c_id::i2c2: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 22); break;
        case i2c_id::i2c3: reg(k_rcc_base + k_rcc_apb1enr) |= (1U << 23); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_disable_i2c_clock(i2c_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case i2c_id::i2c1: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 21); break;
        case i2c_id::i2c2: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 22); break;
        case i2c_id::i2c3: reg(k_rcc_base + k_rcc_apb1enr) &= ~(1U << 23); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_dma_clock(dma_controller controller)
{
    std::uint32_t saved = disable_irq();
    switch (controller)
    {
        case dma_controller::dma1: reg(k_rcc_base + k_rcc_ahb1enr) |= (1U << 21); break;
        case dma_controller::dma2: reg(k_rcc_base + k_rcc_ahb1enr) |= (1U << 22); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_adc_clock(adc_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case adc_id::adc1: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 8); break;
        case adc_id::adc2: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 9); break;
        case adc_id::adc3: reg(k_rcc_base + k_rcc_apb2enr) |= (1U << 10); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_usb_fs_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb2enr) |= (1U << 7);
    restore_irq(saved);
}

void rcc_disable_dma_clock(dma_controller controller)
{
    std::uint32_t saved = disable_irq();
    switch (controller)
    {
        case dma_controller::dma1: reg(k_rcc_base + k_rcc_ahb1enr) &= ~(1U << 21); break;
        case dma_controller::dma2: reg(k_rcc_base + k_rcc_ahb1enr) &= ~(1U << 22); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_rng_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb2enr) |= (1U << 6);
    restore_irq(saved);
}

void rcc_disable_rng_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb2enr) &= ~(1U << 6);
    restore_irq(saved);
}

void rcc_disable_adc_clock(adc_id id)
{
    std::uint32_t saved = disable_irq();
    switch (id)
    {
        case adc_id::adc1: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 8); break;
        case adc_id::adc2: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 9); break;
        case adc_id::adc3: reg(k_rcc_base + k_rcc_apb2enr) &= ~(1U << 10); break;
        default: break;
    }
    restore_irq(saved);
}

void rcc_enable_crc_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb1enr) |= (1U << 12);
    restore_irq(saved);
}

void rcc_disable_crc_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb1enr) &= ~(1U << 12);
    restore_irq(saved);
}

void rcc_disable_usb_fs_clock()
{
    std::uint32_t saved = disable_irq();
    reg(k_rcc_base + k_rcc_ahb2enr) &= ~(1U << 7);
    restore_irq(saved);
}

void rcc_reset_peripheral(std::uint32_t rstr_offset, std::uint8_t bit_pos)
{
    if (bit_pos >= 32U)
    {
        return;
    }

    std::uint32_t saved = disable_irq();
    volatile std::uint32_t& rstr = reg(k_rcc_base + rstr_offset);
    rstr |= (1U << bit_pos);
    rstr &= ~(1U << bit_pos);
    restore_irq(saved);
}
} // namespace hal
} // namespace hephaestus
