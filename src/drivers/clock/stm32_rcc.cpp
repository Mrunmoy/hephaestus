// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"

#include <array>

namespace hephaestus::drivers
{
namespace
{

// ── STM32F207 / STM32F407 RCC Table (RM0033 §6.3, RM0090 §7.3) ─
constexpr std::uint16_t k_f24_ahb1rstr = 0x10U;
constexpr std::uint16_t k_f24_ahb2rstr = 0x14U;
constexpr std::uint16_t k_f24_apb1rstr = 0x20U;
constexpr std::uint16_t k_f24_apb2rstr = 0x24U;
constexpr std::uint16_t k_f24_ahb1enr = 0x30U;
constexpr std::uint16_t k_f24_ahb2enr = 0x34U;
constexpr std::uint16_t k_f24_apb1enr = 0x40U;
constexpr std::uint16_t k_f24_apb2enr = 0x44U;

constexpr std::array<stm32_clock_entry, 28> k_f24_entries = {{
    {clock_token_uart(hal::uart_id::usart1), k_f24_apb2enr, k_f24_apb2rstr, 4U,
     stm32_bus_clock::apb2},
    {clock_token_uart(hal::uart_id::usart2), k_f24_apb1enr, k_f24_apb1rstr, 17U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart3), k_f24_apb1enr, k_f24_apb1rstr, 18U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart4), k_f24_apb1enr, k_f24_apb1rstr, 19U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart5), k_f24_apb1enr, k_f24_apb1rstr, 20U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart6), k_f24_apb2enr, k_f24_apb2rstr, 5U,
     stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi1), k_f24_apb2enr, k_f24_apb2rstr, 12U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi2), k_f24_apb1enr, k_f24_apb1rstr, 14U, stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi3), k_f24_apb1enr, k_f24_apb1rstr, 15U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c1), k_f24_apb1enr, k_f24_apb1rstr, 21U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c2), k_f24_apb1enr, k_f24_apb1rstr, 22U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c3), k_f24_apb1enr, k_f24_apb1rstr, 23U, stm32_bus_clock::apb1},
    {clock_token_dma(hal::dma_controller::dma1), k_f24_ahb1enr, k_f24_ahb1rstr, 21U,
     stm32_bus_clock::ahb},
    {clock_token_dma(hal::dma_controller::dma2), k_f24_ahb1enr, k_f24_ahb1rstr, 22U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::rng), k_f24_ahb2enr, k_f24_ahb2rstr, 6U,
     stm32_bus_clock::clk48},
    {make_clock_token(clock_domain_id::crc), k_f24_ahb1enr, k_f24_ahb1rstr, 12U,
     stm32_bus_clock::ahb},
    {clock_token_adc(hal::adc_id::adc1), k_f24_apb2enr, k_f24_apb2rstr, 8U, stm32_bus_clock::apb2},
    {clock_token_adc(hal::adc_id::adc2), k_f24_apb2enr, k_f24_apb2rstr, 9U, stm32_bus_clock::apb2},
    {clock_token_adc(hal::adc_id::adc3), k_f24_apb2enr, k_f24_apb2rstr, 10U, stm32_bus_clock::apb2},
    {make_clock_token(clock_domain_id::usb), k_f24_ahb2enr, k_f24_ahb2rstr, 7U,
     stm32_bus_clock::clk48},
    {clock_token_timer(hal::timer_id::tim2), k_f24_apb1enr, k_f24_apb1rstr, 0U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim3), k_f24_apb1enr, k_f24_apb1rstr, 1U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim4), k_f24_apb1enr, k_f24_apb1rstr, 2U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim5), k_f24_apb1enr, k_f24_apb1rstr, 3U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim6), k_f24_apb1enr, k_f24_apb1rstr, 4U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim7), k_f24_apb1enr, k_f24_apb1rstr, 5U,
     stm32_bus_clock::apb1_timer},
    {make_clock_token(clock_domain_id::sdio), k_f24_apb2enr, k_f24_apb2rstr, 11U,
     stm32_bus_clock::apb2},
    {make_clock_token(clock_domain_id::pwr), k_f24_apb1enr, k_f24_apb1rstr, 28U,
     stm32_bus_clock::apb1},
}};

// ── STM32F746 RCC Table (RM0385 §5.3.10-§5.3.14) ────────────
constexpr std::uint16_t k_f7_ahb1rstr = 0x10U;
constexpr std::uint16_t k_f7_ahb2rstr = 0x14U;
constexpr std::uint16_t k_f7_ahb3rstr = 0x18U;
constexpr std::uint16_t k_f7_apb1rstr = 0x20U;
constexpr std::uint16_t k_f7_apb2rstr = 0x24U;
constexpr std::uint16_t k_f7_ahb1enr = 0x30U;
constexpr std::uint16_t k_f7_ahb2enr = 0x34U;
constexpr std::uint16_t k_f7_ahb3enr = 0x38U;
constexpr std::uint16_t k_f7_apb1enr = 0x40U;
constexpr std::uint16_t k_f7_apb2enr = 0x44U;

constexpr std::array<stm32_clock_entry, 60> k_f7_entries = {{
    {clock_token_uart(hal::uart_id::usart1), k_f7_apb2enr, k_f7_apb2rstr, 4U,
     stm32_bus_clock::apb2},
    {clock_token_uart(hal::uart_id::usart2), k_f7_apb1enr, k_f7_apb1rstr, 17U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart3), k_f7_apb1enr, k_f7_apb1rstr, 18U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart4), k_f7_apb1enr, k_f7_apb1rstr, 19U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart5), k_f7_apb1enr, k_f7_apb1rstr, 20U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart6), k_f7_apb2enr, k_f7_apb2rstr, 5U,
     stm32_bus_clock::apb2},
    // UART7/UART8 have no hal::uart_id yet. Tokens 7 and 8 keep them gateable.
    {make_clock_token(clock_domain_id::uart, 7U), k_f7_apb1enr, k_f7_apb1rstr, 30U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::uart, 8U), k_f7_apb1enr, k_f7_apb1rstr, 31U,
     stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi1), k_f7_apb2enr, k_f7_apb2rstr, 12U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi2), k_f7_apb1enr, k_f7_apb1rstr, 14U, stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi3), k_f7_apb1enr, k_f7_apb1rstr, 15U, stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi4), k_f7_apb2enr, k_f7_apb2rstr, 13U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi5), k_f7_apb2enr, k_f7_apb2rstr, 20U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi6), k_f7_apb2enr, k_f7_apb2rstr, 21U, stm32_bus_clock::apb2},
    {clock_token_i2c(hal::i2c_id::i2c1), k_f7_apb1enr, k_f7_apb1rstr, 21U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c2), k_f7_apb1enr, k_f7_apb1rstr, 22U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c3), k_f7_apb1enr, k_f7_apb1rstr, 23U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c4), k_f7_apb1enr, k_f7_apb1rstr, 24U, stm32_bus_clock::apb1},
    {clock_token_dma(hal::dma_controller::dma1), k_f7_ahb1enr, k_f7_ahb1rstr, 21U,
     stm32_bus_clock::ahb},
    {clock_token_dma(hal::dma_controller::dma2), k_f7_ahb1enr, k_f7_ahb1rstr, 22U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::rng), k_f7_ahb2enr, k_f7_ahb2rstr, 6U,
     stm32_bus_clock::clk48},
    {make_clock_token(clock_domain_id::crc), k_f7_ahb1enr, k_f7_ahb1rstr, 12U,
     stm32_bus_clock::ahb},
    {clock_token_adc(hal::adc_id::adc1), k_f7_apb2enr, k_f7_apb2rstr, 8U, stm32_bus_clock::apb2},
    {clock_token_adc(hal::adc_id::adc2), k_f7_apb2enr, k_f7_apb2rstr, 9U, stm32_bus_clock::apb2},
    {clock_token_adc(hal::adc_id::adc3), k_f7_apb2enr, k_f7_apb2rstr, 10U, stm32_bus_clock::apb2},
    // Instance 0 is OTG_FS, 1 is OTG_HS, 2 is the OTG_HS ULPI interface clock.
    {make_clock_token(clock_domain_id::usb), k_f7_ahb2enr, k_f7_ahb2rstr, 7U,
     stm32_bus_clock::clk48},
    {make_clock_token(clock_domain_id::usb, 1U), k_f7_ahb1enr, k_f7_ahb1rstr, 29U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::usb, 2U), k_f7_ahb1enr, k_f7_ahb1rstr, 30U,
     stm32_bus_clock::ahb},
    {clock_token_timer(hal::timer_id::tim2), k_f7_apb1enr, k_f7_apb1rstr, 0U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim3), k_f7_apb1enr, k_f7_apb1rstr, 1U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim4), k_f7_apb1enr, k_f7_apb1rstr, 2U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim5), k_f7_apb1enr, k_f7_apb1rstr, 3U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim6), k_f7_apb1enr, k_f7_apb1rstr, 4U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim7), k_f7_apb1enr, k_f7_apb1rstr, 5U,
     stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(1U), k_f7_apb2enr, k_f7_apb2rstr, 0U, stm32_bus_clock::apb2_timer},
    {clock_token_stm32_tim(8U), k_f7_apb2enr, k_f7_apb2rstr, 1U, stm32_bus_clock::apb2_timer},
    {clock_token_stm32_tim(9U), k_f7_apb2enr, k_f7_apb2rstr, 16U, stm32_bus_clock::apb2_timer},
    {clock_token_stm32_tim(10U), k_f7_apb2enr, k_f7_apb2rstr, 17U, stm32_bus_clock::apb2_timer},
    {clock_token_stm32_tim(11U), k_f7_apb2enr, k_f7_apb2rstr, 18U, stm32_bus_clock::apb2_timer},
    {clock_token_stm32_tim(2U), k_f7_apb1enr, k_f7_apb1rstr, 0U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(3U), k_f7_apb1enr, k_f7_apb1rstr, 1U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(4U), k_f7_apb1enr, k_f7_apb1rstr, 2U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(5U), k_f7_apb1enr, k_f7_apb1rstr, 3U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(6U), k_f7_apb1enr, k_f7_apb1rstr, 4U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(7U), k_f7_apb1enr, k_f7_apb1rstr, 5U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(12U), k_f7_apb1enr, k_f7_apb1rstr, 6U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(13U), k_f7_apb1enr, k_f7_apb1rstr, 7U, stm32_bus_clock::apb1_timer},
    {clock_token_stm32_tim(14U), k_f7_apb1enr, k_f7_apb1rstr, 8U, stm32_bus_clock::apb1_timer},
    // SDMMCCLK defaults to PLL48CLK (RCC_DCKCFGR2.SDMMC1SEL = 0).
    {make_clock_token(clock_domain_id::sdio), k_f7_apb2enr, k_f7_apb2rstr, 11U,
     stm32_bus_clock::clk48},
    {make_clock_token(clock_domain_id::pwr), k_f7_apb1enr, k_f7_apb1rstr, 28U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::can, 0U), k_f7_apb1enr, k_f7_apb1rstr, 25U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::can, 1U), k_f7_apb1enr, k_f7_apb1rstr, 26U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::dac), k_f7_apb1enr, k_f7_apb1rstr, 29U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::wwdg), k_f7_apb1enr, k_f7_apb1rstr, 11U,
     stm32_bus_clock::apb1},
    {make_clock_token(clock_domain_id::syscfg), k_f7_apb2enr, k_f7_apb2rstr, 14U,
     stm32_bus_clock::apb2},
    {make_clock_token(clock_domain_id::qspi), k_f7_ahb3enr, k_f7_ahb3rstr, 1U,
     stm32_bus_clock::ahb},
    // ETHMACRST (AHB1RSTR bit 25) resets MAC, TX, RX, and PTP together, so only instance 0
    // (MAC) has a reset bit. AHB1RSTR bits 26..28 are reserved: instances 1..3 (MACTX, MACRX,
    // MACPTP clock enables) carry no reset register, and reset_peripheral() refuses them.
    {make_clock_token(clock_domain_id::eth, 0U), k_f7_ahb1enr, k_f7_ahb1rstr, 25U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::eth, 1U), k_f7_ahb1enr, k_stm32_no_reset_register, 26U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::eth, 2U), k_f7_ahb1enr, k_stm32_no_reset_register, 27U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::eth, 3U), k_f7_ahb1enr, k_stm32_no_reset_register, 28U,
     stm32_bus_clock::ahb},
}};

// ── STM32H743 RCC Table (RM0433 §8.7) ────────────────────────
constexpr std::uint16_t k_h7_ahb3rstr = 0x7CU;
constexpr std::uint16_t k_h7_ahb3enr = 0xD4U;
constexpr std::uint16_t k_h7_ahb1rstr = 0x80U;
constexpr std::uint16_t k_h7_ahb2rstr = 0x84U;
constexpr std::uint16_t k_h7_ahb4rstr = 0x88U;
constexpr std::uint16_t k_h7_apb1lrstr = 0x90U;
constexpr std::uint16_t k_h7_apb2rstr = 0x98U;
constexpr std::uint16_t k_h7_apb4rstr = 0x9CU;
constexpr std::uint16_t k_h7_ahb1enr = 0xD8U;
constexpr std::uint16_t k_h7_ahb2enr = 0xDCU;
constexpr std::uint16_t k_h7_ahb4enr = 0xE0U;
constexpr std::uint16_t k_h7_apb1lenr = 0xE8U;
constexpr std::uint16_t k_h7_apb2enr = 0xF0U;
constexpr std::uint16_t k_h7_apb4enr = 0xF4U;

constexpr std::array<stm32_clock_entry, 33> k_h7_entries = {{
    {clock_token_uart(hal::uart_id::usart1), k_h7_apb2enr, k_h7_apb2rstr, 4U,
     stm32_bus_clock::apb2},
    {clock_token_uart(hal::uart_id::usart2), k_h7_apb1lenr, k_h7_apb1lrstr, 17U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart3), k_h7_apb1lenr, k_h7_apb1lrstr, 18U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart4), k_h7_apb1lenr, k_h7_apb1lrstr, 19U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::uart5), k_h7_apb1lenr, k_h7_apb1lrstr, 20U,
     stm32_bus_clock::apb1},
    {clock_token_uart(hal::uart_id::usart6), k_h7_apb2enr, k_h7_apb2rstr, 5U,
     stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi1), k_h7_apb2enr, k_h7_apb2rstr, 12U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi2), k_h7_apb1lenr, k_h7_apb1lrstr, 14U, stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi3), k_h7_apb1lenr, k_h7_apb1lrstr, 15U, stm32_bus_clock::apb1},
    {clock_token_spi(hal::spi_id::spi4), k_h7_apb2enr, k_h7_apb2rstr, 13U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi5), k_h7_apb2enr, k_h7_apb2rstr, 20U, stm32_bus_clock::apb2},
    {clock_token_spi(hal::spi_id::spi6), k_h7_apb4enr, k_h7_apb4rstr, 5U, stm32_bus_clock::apb4},
    {clock_token_i2c(hal::i2c_id::i2c1), k_h7_apb1lenr, k_h7_apb1lrstr, 21U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c2), k_h7_apb1lenr, k_h7_apb1lrstr, 22U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c3), k_h7_apb1lenr, k_h7_apb1lrstr, 23U, stm32_bus_clock::apb1},
    {clock_token_i2c(hal::i2c_id::i2c4), k_h7_apb4enr, k_h7_apb4rstr, 7U, stm32_bus_clock::apb4},
    {make_clock_token(clock_domain_id::dma, 2U), k_h7_ahb3enr, k_h7_ahb3rstr, 0U,
     stm32_bus_clock::ahb},
    {clock_token_dma(hal::dma_controller::dma1), k_h7_ahb1enr, k_h7_ahb1rstr, 0U,
     stm32_bus_clock::ahb},
    {clock_token_dma(hal::dma_controller::dma2), k_h7_ahb1enr, k_h7_ahb1rstr, 1U,
     stm32_bus_clock::ahb},
    {make_clock_token(clock_domain_id::rng), k_h7_ahb2enr, k_h7_ahb2rstr, 6U,
     stm32_bus_clock::clk48},
    {make_clock_token(clock_domain_id::crc), k_h7_ahb4enr, k_h7_ahb4rstr, 19U,
     stm32_bus_clock::ahb},
    {clock_token_adc(hal::adc_id::adc1), k_h7_ahb1enr, k_h7_ahb1rstr, 5U, stm32_bus_clock::ahb},
    {clock_token_adc(hal::adc_id::adc2), k_h7_ahb1enr, k_h7_ahb1rstr, 5U, stm32_bus_clock::ahb},
    {clock_token_adc(hal::adc_id::adc3), k_h7_ahb4enr, k_h7_ahb4rstr, 24U, stm32_bus_clock::apb4},
    {make_clock_token(clock_domain_id::usb), k_h7_ahb1enr, k_h7_ahb1rstr, 27U,
     stm32_bus_clock::clk48},
    {clock_token_timer(hal::timer_id::tim2), k_h7_apb1lenr, k_h7_apb1lrstr, 0U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim3), k_h7_apb1lenr, k_h7_apb1lrstr, 1U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim4), k_h7_apb1lenr, k_h7_apb1lrstr, 2U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim5), k_h7_apb1lenr, k_h7_apb1lrstr, 3U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim6), k_h7_apb1lenr, k_h7_apb1lrstr, 4U,
     stm32_bus_clock::apb1_timer},
    {clock_token_timer(hal::timer_id::tim7), k_h7_apb1lenr, k_h7_apb1lrstr, 5U,
     stm32_bus_clock::apb1_timer},
    {make_clock_token(clock_domain_id::rtc), k_h7_apb4enr, k_h7_apb4rstr, 16U,
     stm32_bus_clock::apb4},
    // RM0433 §8.7.41 RCC_AHB4ENR bit 21: BDMA and DMAMUX2.
    {make_clock_token(clock_domain_id::dma, 3U), k_h7_ahb4enr, k_h7_ahb4rstr, 21U,
     stm32_bus_clock::ahb},
}};

} // namespace

const stm32_rcc_descriptor k_stm32f207_rcc_desc{
    0x40023800U, k_f24_ahb1enr, k_f24_ahb1rstr, 9U, k_f24_entries.data(), k_f24_entries.size()};

const stm32_rcc_descriptor k_stm32f407_rcc_desc{
    0x40023800U, k_f24_ahb1enr, k_f24_ahb1rstr, 9U, k_f24_entries.data(), k_f24_entries.size()};

const stm32_rcc_descriptor k_stm32f746_rcc_desc{
    0x40023800U, k_f7_ahb1enr, k_f7_ahb1rstr, 11U, k_f7_entries.data(), k_f7_entries.size()};

const stm32_rcc_descriptor k_stm32h743_rcc_desc{
    0x58024400U, k_h7_ahb4enr, k_h7_ahb4rstr, 11U, k_h7_entries.data(), k_h7_entries.size()};

stm32_rcc_clock_gate::stm32_rcc_clock_gate(const stm32_rcc_descriptor& desc, core::mmio_bus& bus,
                                           core::irq_guard_policy& irq_guard,
                                           const std::uint32_t* sysclk_hz,
                                           const std::uint32_t* apb1_hz,
                                           const std::uint32_t* apb2_hz,
                                           std::uint32_t clk48_hz) noexcept
    : m_desc(&desc)
    , m_bus(&bus)
    , m_irq_guard(&irq_guard)
    , m_sysclk_hz(sysclk_hz)
    , m_apb1_hz(apb1_hz)
    , m_apb2_hz(apb2_hz)
    , m_clk48_hz(clk48_hz)
{
}

bool stm32_rcc_clock_gate::resolve_register(std::uint32_t token, std::uint16_t& enr_offset,
                                            std::uint16_t& rstr_offset, std::uint8_t& bit,
                                            stm32_bus_clock& bus_clock) const noexcept
{
    if (m_desc == nullptr)
    {
        return false;
    }

    const std::uint8_t domain = static_cast<std::uint8_t>(token >> 8U);
    const std::uint8_t inst = static_cast<std::uint8_t>(token & 0xFFU);
    if (domain == static_cast<std::uint8_t>(clock_domain_id::gpio))
    {
        if (inst >= m_desc->gpio_port_count)
        {
            return false;
        }
        enr_offset = m_desc->gpio_enr_offset;
        rstr_offset = m_desc->gpio_rstr_offset;
        bit = inst;
        bus_clock = stm32_bus_clock::ahb;
        return true;
    }

    for (std::size_t i = 0U; i < m_desc->entry_count; ++i)
    {
        if (m_desc->entries[i].token == token)
        {
            enr_offset = m_desc->entries[i].enr_offset;
            rstr_offset = m_desc->entries[i].rstr_offset;
            bit = m_desc->entries[i].bit;
            bus_clock = m_desc->entries[i].bus_clock;
            return true;
        }
    }
    return false;
}

std::int32_t stm32_rcc_clock_gate::write_enable_bit(std::uint16_t offset, std::uint8_t bit,
                                                    bool enable) noexcept
{
    if (m_bus == nullptr || m_irq_guard == nullptr || m_desc == nullptr || bit >= 32U)
    {
        return hal::error::k_invalid;
    }

    m_bus->clear_bus_fault();
    const std::uint32_t mask = 1U << bit;
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        if (enable)
        {
            m_bus->set_bits32(m_desc->base, offset, mask);
            // Mandatory readback for peripheral clock enable propagation
            // (ES0005 §2.1.11, ES0182 §2.1.13, RM0090 §5.2.12).
            m_bus->read_discard32(m_desc->base, offset);
        }
        else
        {
            m_bus->clear_bits32(m_desc->base, offset, mask);
        }
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_rcc_clock_gate::enable_peripheral(std::uint32_t token) noexcept
{
    const std::uint8_t domain = static_cast<std::uint8_t>(token >> 8U);
    if (domain == static_cast<std::uint8_t>(clock_domain_id::gpio))
    {
        const std::uint8_t port_idx = static_cast<std::uint8_t>(token & 0xFFU);
        if (m_desc != nullptr && port_idx >= m_desc->gpio_port_count)
        {
            return hal::error::k_invalid;
        }
    }

    std::uint16_t enr = 0U;
    std::uint16_t rstr = 0U;
    std::uint8_t bit = 0U;
    stm32_bus_clock bus_clk = stm32_bus_clock::apb1;
    if (!resolve_register(token, enr, rstr, bit, bus_clk))
    {
        return hal::error::k_no_entry;
    }
    bit_hold* hold = hold_for(enr, bit, true);
    if (hold == nullptr)
    {
        return hal::error::k_no_mem;
    }
    if (hold->count == 0U)
    {
        const std::int32_t rc = write_enable_bit(enr, bit, true);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    if (hold->count < 255U)
    {
        ++hold->count;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_rcc_clock_gate::disable_peripheral(std::uint32_t token) noexcept
{
    const std::uint8_t domain = static_cast<std::uint8_t>(token >> 8U);
    if (domain == static_cast<std::uint8_t>(clock_domain_id::gpio))
    {
        const std::uint8_t port_idx = static_cast<std::uint8_t>(token & 0xFFU);
        if (m_desc != nullptr && port_idx >= m_desc->gpio_port_count)
        {
            return hal::error::k_invalid;
        }
    }

    std::uint16_t enr = 0U;
    std::uint16_t rstr = 0U;
    std::uint8_t bit = 0U;
    stm32_bus_clock bus_clk = stm32_bus_clock::apb1;
    if (!resolve_register(token, enr, rstr, bit, bus_clk))
    {
        return hal::error::k_no_entry;
    }
    bit_hold* hold = hold_for(enr, bit, false);
    if (hold == nullptr || hold->count == 0U)
    {
        return write_enable_bit(enr, bit, false);
    }
    --hold->count;
    if (hold->count != 0U)
    {
        return hal::error::k_ok;
    }
    return write_enable_bit(enr, bit, false);
}

stm32_rcc_clock_gate::bit_hold*
stm32_rcc_clock_gate::hold_for(std::uint16_t offset, std::uint8_t bit, bool create) noexcept
{
    bit_hold* free_slot = nullptr;
    for (bit_hold& slot : m_holds)
    {
        if (slot.offset == offset && slot.bit == bit)
        {
            return &slot;
        }
        if (free_slot == nullptr && slot.count == 0U && slot.offset == 0xFFFFU)
        {
            free_slot = &slot;
        }
    }
    if (!create || free_slot == nullptr)
    {
        return nullptr;
    }
    free_slot->offset = offset;
    free_slot->bit = bit;
    free_slot->count = 0U;
    return free_slot;
}

std::uint32_t stm32_rcc_clock_gate::peripheral_clock_hz(std::uint32_t token) const noexcept
{
    std::uint16_t enr = 0U;
    std::uint16_t rstr = 0U;
    std::uint8_t bit = 0U;
    stm32_bus_clock bus_clk = stm32_bus_clock::apb1;
    if (!resolve_register(token, enr, rstr, bit, bus_clk))
    {
        return 0U;
    }

    const std::uint32_t sysclk = (m_sysclk_hz != nullptr) ? *m_sysclk_hz : 0U;
    const std::uint32_t apb1 = (m_apb1_hz != nullptr) ? *m_apb1_hz : 0U;
    const std::uint32_t apb2 = (m_apb2_hz != nullptr) ? *m_apb2_hz : 0U;

    switch (bus_clk)
    {
        case stm32_bus_clock::sysclk:
        case stm32_bus_clock::ahb: return sysclk;
        case stm32_bus_clock::apb1:
        case stm32_bus_clock::apb4: return apb1;
        case stm32_bus_clock::apb1_timer:
            // When APB1 prescaler != 1, STM32 timer clocks run at 2 * PCLK1 (RM0090 §7.2).
            return (apb1 > 0U && sysclk > apb1) ? (apb1 * 2U) : apb1;
        case stm32_bus_clock::apb2: return apb2;
        case stm32_bus_clock::apb2_timer: return (apb2 > 0U && sysclk > apb2) ? (apb2 * 2U) : apb2;
        case stm32_bus_clock::clk48: return m_clk48_hz;
        default: return 0U;
    }
}

std::int32_t stm32_rcc_clock_gate::reset_peripheral(std::uint32_t token) noexcept
{
    std::uint16_t enr = 0U;
    std::uint16_t rstr = 0U;
    std::uint8_t bit = 0U;
    stm32_bus_clock bus_clk = stm32_bus_clock::apb1;
    if (!resolve_register(token, enr, rstr, bit, bus_clk))
    {
        return hal::error::k_no_entry;
    }
    if (rstr == k_stm32_no_reset_register)
    {
        return hal::error::k_no_sys;
    }
    return reset_register_bit(rstr, bit);
}

std::int32_t stm32_rcc_clock_gate::reset_register_bit(std::uint32_t rstr_offset,
                                                      std::uint8_t bit_pos) noexcept
{
    if (m_bus == nullptr || m_irq_guard == nullptr || m_desc == nullptr || bit_pos >= 32U ||
        (rstr_offset & 0x3U) != 0U)
    {
        return hal::error::k_invalid;
    }

    m_bus->clear_bus_fault();
    const std::uint32_t mask = 1U << bit_pos;
    {
        const core::irq_lock_guard lock(*m_irq_guard);
        m_bus->set_bits32(m_desc->base, rstr_offset, mask);
        m_bus->clear_bits32(m_desc->base, rstr_offset, mask);
    }
    return m_bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

} // namespace hephaestus::drivers
