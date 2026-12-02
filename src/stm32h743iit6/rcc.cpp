// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_rcc_base = 0x58024400;
constexpr std::uint32_t k_ahb1enr = 0xD8;
constexpr std::uint32_t k_ahb4enr = 0xE0;
constexpr std::uint32_t k_apb1lenr = 0xE8;
constexpr std::uint32_t k_apb2enr = 0xF0;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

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

void set_bit(std::uint32_t offset, std::uint8_t bit, bool enable)
{
    std::uint32_t saved = disable_irq();
    if (enable)
    {
        reg(k_rcc_base + offset) |= (1U << bit);
    }
    else
    {
        reg(k_rcc_base + offset) &= ~(1U << bit);
    }
    restore_irq(saved);
}
} // namespace

namespace hephaestus
{
namespace hal
{
void rcc_enable_gpio_clock(gpio_port port)
{
    set_bit(k_ahb4enr, static_cast<std::uint8_t>(port), true);
}

void rcc_disable_gpio_clock(gpio_port port)
{
    set_bit(k_ahb4enr, static_cast<std::uint8_t>(port), false);
}

void rcc_enable_uart_clock(uart_id id)
{
    switch (id)
    {
        case uart_id::usart1: set_bit(k_apb2enr, 4, true); break;
        case uart_id::usart2: set_bit(k_apb1lenr, 17, true); break;
        case uart_id::usart3: set_bit(k_apb1lenr, 18, true); break;
        case uart_id::uart4: set_bit(k_apb1lenr, 19, true); break;
        case uart_id::uart5: set_bit(k_apb1lenr, 20, true); break;
        case uart_id::usart6: set_bit(k_apb2enr, 5, true); break;
        default: break;
    }
}

void rcc_disable_uart_clock(uart_id id)
{
    switch (id)
    {
        case uart_id::usart1: set_bit(k_apb2enr, 4, false); break;
        case uart_id::usart2: set_bit(k_apb1lenr, 17, false); break;
        case uart_id::usart3: set_bit(k_apb1lenr, 18, false); break;
        case uart_id::uart4: set_bit(k_apb1lenr, 19, false); break;
        case uart_id::uart5: set_bit(k_apb1lenr, 20, false); break;
        case uart_id::usart6: set_bit(k_apb2enr, 5, false); break;
        default: break;
    }
}

void rcc_enable_spi_clock(spi_id id)
{
    switch (id)
    {
        case spi_id::spi1: set_bit(k_apb2enr, 12, true); break;
        case spi_id::spi2: set_bit(k_apb1lenr, 14, true); break;
        case spi_id::spi3: set_bit(k_apb1lenr, 15, true); break;
        default: break;
    }
}

void rcc_disable_spi_clock(spi_id id)
{
    switch (id)
    {
        case spi_id::spi1: set_bit(k_apb2enr, 12, false); break;
        case spi_id::spi2: set_bit(k_apb1lenr, 14, false); break;
        case spi_id::spi3: set_bit(k_apb1lenr, 15, false); break;
        default: break;
    }
}

void rcc_enable_i2c_clock(i2c_id id)
{
    switch (id)
    {
        case i2c_id::i2c1: set_bit(k_apb1lenr, 21, true); break;
        case i2c_id::i2c2: set_bit(k_apb1lenr, 22, true); break;
        case i2c_id::i2c3: set_bit(k_apb1lenr, 23, true); break;
        default: break;
    }
}

void rcc_disable_i2c_clock(i2c_id id)
{
    switch (id)
    {
        case i2c_id::i2c1: set_bit(k_apb1lenr, 21, false); break;
        case i2c_id::i2c2: set_bit(k_apb1lenr, 22, false); break;
        case i2c_id::i2c3: set_bit(k_apb1lenr, 23, false); break;
        default: break;
    }
}

void rcc_enable_dma_clock(dma_controller controller)
{
    switch (controller)
    {
        case dma_controller::dma1: set_bit(k_ahb1enr, 0, true); break;
        case dma_controller::dma2: set_bit(k_ahb1enr, 1, true); break;
        default: break;
    }
}

void rcc_disable_dma_clock(dma_controller controller)
{
    switch (controller)
    {
        case dma_controller::dma1: set_bit(k_ahb1enr, 0, false); break;
        case dma_controller::dma2: set_bit(k_ahb1enr, 1, false); break;
        default: break;
    }
}

void rcc_enable_adc_clock(adc_id id)
{
    if (id == adc_id::adc3)
    {
        set_bit(k_ahb4enr, 24, true);
    }
    else
    {
        set_bit(k_ahb1enr, 5, true);
    }
}

void rcc_disable_adc_clock(adc_id id)
{
    if (id == adc_id::adc3)
    {
        set_bit(k_ahb4enr, 24, false);
    }
    else
    {
        set_bit(k_ahb1enr, 5, false);
    }
}

void rcc_enable_usb_fs_clock()
{
    set_bit(k_ahb1enr, 27, true);
}

void rcc_disable_usb_fs_clock()
{
    set_bit(k_ahb1enr, 27, false);
}

void rcc_enable_rng_clock()
{
    set_bit(0xDC, 6, true); // AHB2ENR
}

void rcc_disable_rng_clock()
{
    set_bit(0xDC, 6, false);
}

void rcc_enable_crc_clock()
{
    set_bit(k_ahb4enr, 19, true);
}

void rcc_disable_crc_clock()
{
    set_bit(k_ahb4enr, 19, false);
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
