// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once

#include "hephaestus/hal/error.hpp"
/// @file rcc.hpp
/// @brief Peripheral clock and reset control.

#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/spi.hpp"
#include "hephaestus/hal/uart.hpp"

namespace hephaestus
{
namespace hal
{
/// @brief Enable the GPIO clock.
/// @param port GPIO port.
// ── enable ───────────────────────────────────────────────────
void rcc_enable_gpio_clock(gpio_port port);
/// @brief Enable the UART clock.
/// @param id Peripheral instance.
void rcc_enable_uart_clock(uart_id id);
/// @brief Enable the SPI clock.
/// @param id Peripheral instance.
void rcc_enable_spi_clock(spi_id id);
/// @brief Enable the I2C clock.
/// @param id Peripheral instance.
void rcc_enable_i2c_clock(i2c_id id);
/// @brief Enable the DMA clock.
/// @param controller DMA controller.
void rcc_enable_dma_clock(dma_controller controller);
/// @brief Enable the RNG clock.
void rcc_enable_rng_clock();
/// @brief Enable the CRC clock.
void rcc_enable_crc_clock();
/// @brief Enable the ADC clock.
/// @param id Peripheral instance.
void rcc_enable_adc_clock(adc_id id);
/// @brief Enable the USB full-speed clock.
void rcc_enable_usb_fs_clock();

/// @brief Disable the GPIO clock.
/// @param port GPIO port.
// ── disable ──────────────────────────────────────────────────
void rcc_disable_gpio_clock(gpio_port port);
/// @brief Disable the UART clock.
/// @param id Peripheral instance.
void rcc_disable_uart_clock(uart_id id);
/// @brief Disable the SPI clock.
/// @param id Peripheral instance.
void rcc_disable_spi_clock(spi_id id);
/// @brief Disable the I2C clock.
/// @param id Peripheral instance.
void rcc_disable_i2c_clock(i2c_id id);
/// @brief Disable the DMA clock.
/// @param controller DMA controller.
void rcc_disable_dma_clock(dma_controller controller);
/// @brief Disable the RNG clock.
void rcc_disable_rng_clock();
/// @brief Disable the CRC clock.
void rcc_disable_crc_clock();
/// @brief Disable the ADC clock.
/// @param id Peripheral instance.
void rcc_disable_adc_clock(adc_id id);
/// @brief Disable the USB full-speed clock.
void rcc_disable_usb_fs_clock();

/// @brief Reset a peripheral via its RCC reset register. Asserts then deasserts the reset bit at
/// the given position. rstr_offset: byte offset of the RCC reset register from RCC base (e.g., 0x20
/// for APB1RSTR, 0x24 for APB2RSTR) bit_pos: bit position (0-31) within the reset register.
/// @param rstr_offset Reset-register word offset.
/// @param bit_pos Bit index in the reset register.
// ── reset ────────────────────────────────────────────────────
void rcc_reset_peripheral(std::uint32_t rstr_offset, std::uint8_t bit_pos);

} // namespace hal
} // namespace hephaestus
