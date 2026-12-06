// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock RCC implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/rcc.cpp at link time.

#include "hephaestus/hal/rcc.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void rcc_enable_gpio_clock(gpio_port port)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"gpio", static_cast<std::uint8_t>(port)});
}

void rcc_disable_gpio_clock(gpio_port port)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"gpio", static_cast<std::uint8_t>(port)});
}

void rcc_enable_uart_clock(uart_id id)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"uart", static_cast<std::uint8_t>(id)});
}

void rcc_disable_uart_clock(uart_id id)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"uart", static_cast<std::uint8_t>(id)});
}

void rcc_enable_spi_clock(spi_id id)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"spi", static_cast<std::uint8_t>(id)});
}

void rcc_disable_spi_clock(spi_id id)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"spi", static_cast<std::uint8_t>(id)});
}

void rcc_enable_i2c_clock(i2c_id id)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"i2c", static_cast<std::uint8_t>(id)});
}

void rcc_disable_i2c_clock(i2c_id id)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"i2c", static_cast<std::uint8_t>(id)});
}

void rcc_enable_dma_clock(dma_controller controller)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back(
        {"dma", static_cast<std::uint8_t>(controller)});
}

void rcc_disable_dma_clock(dma_controller controller)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back(
        {"dma", static_cast<std::uint8_t>(controller)});
}

void rcc_enable_rng_clock()
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"rng", 0});
}

void rcc_disable_rng_clock()
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"rng", 0});
}

void rcc_enable_adc_clock(adc_id id)
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"adc", static_cast<std::uint8_t>(id)});
}

void rcc_disable_adc_clock(adc_id id)
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"adc", static_cast<std::uint8_t>(id)});
}

void rcc_enable_crc_clock()
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"crc", 0});
}

void rcc_disable_crc_clock()
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"crc", 0});
}

void rcc_enable_usb_fs_clock()
{
    ::hephaestus::test::g_rcc_enable_calls.push_back({"usbfs", 0});
}

void rcc_disable_usb_fs_clock()
{
    ::hephaestus::test::g_rcc_disable_calls.push_back({"usbfs", 0});
}

void rcc_reset_peripheral(std::uint32_t rstr_offset, std::uint8_t bit_pos)
{
    ::hephaestus::test::g_rcc_reset_calls.push_back({rstr_offset, bit_pos});
}
} // namespace hal
} // namespace hephaestus
