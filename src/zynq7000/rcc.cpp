// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/rcc.hpp"

#include "hephaestus/drivers/clock_control.hpp"
#include "soc_env.hpp"

namespace hephaestus
{
namespace hal
{

void rcc_enable_gpio_clock(gpio_port port)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().enable_peripheral(drivers::clock_token_gpio(port));
}

void rcc_enable_uart_clock(uart_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().enable_peripheral(drivers::clock_token_uart(id));
}

void rcc_enable_spi_clock(spi_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().enable_peripheral(drivers::clock_token_spi(id));
}

void rcc_enable_i2c_clock(i2c_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().enable_peripheral(drivers::clock_token_i2c(id));
}

void rcc_enable_dma_clock(dma_controller controller)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().enable_peripheral(drivers::clock_token_dma(controller));
}

void rcc_enable_rng_clock() {}

void rcc_enable_crc_clock() {}

void rcc_enable_adc_clock(adc_id /* id */) {}

void rcc_enable_usb_fs_clock()
{
    [[maybe_unused]] const std::int32_t rc = soc::slcr_gate().enable_peripheral(
        drivers::make_clock_token(drivers::clock_domain_id::usb, 0U));
}

void rcc_disable_gpio_clock(gpio_port port)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().disable_peripheral(drivers::clock_token_gpio(port));
}

void rcc_disable_uart_clock(uart_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().disable_peripheral(drivers::clock_token_uart(id));
}

void rcc_disable_spi_clock(spi_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().disable_peripheral(drivers::clock_token_spi(id));
}

void rcc_disable_i2c_clock(i2c_id id)
{
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().disable_peripheral(drivers::clock_token_i2c(id));
}

void rcc_disable_dma_clock(dma_controller /* controller */) {}

void rcc_disable_rng_clock() {}

void rcc_disable_crc_clock() {}

void rcc_disable_adc_clock(adc_id /* id */) {}

void rcc_disable_usb_fs_clock()
{
    [[maybe_unused]] const std::int32_t rc = soc::slcr_gate().disable_peripheral(
        drivers::make_clock_token(drivers::clock_domain_id::usb, 0U));
}

void rcc_reset_peripheral(std::uint32_t rstr_offset, std::uint8_t bit_pos)
{
    if (bit_pos >= 32U)
    {
        return;
    }
    [[maybe_unused]] const std::int32_t rc =
        soc::slcr_gate().pulse_reset(rstr_offset, 1U << bit_pos);
}

} // namespace hal
} // namespace hephaestus
