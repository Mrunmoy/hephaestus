// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/sd_driver.hpp"

namespace hephaestus::drivers
{

hal::sdio_error stm32_sd_spi::configure_spi(hal::spi_baud_prescaler prescaler) noexcept
{
    hal::spi_config cfg{};
    cfg.id = m_desc.spi;
    cfg.mode = hal::spi_mode::mode0;
    cfg.prescaler = prescaler;
    cfg.data_size = hal::spi_data_size::bits8;
    cfg.bit_order = hal::spi_bit_order::msb_first;
    cfg.master = true;
    cfg.software_nss = true;
    const std::int32_t rc = m_spi.init(cfg);
    return (rc == hal::error::k_ok) ? hal::sdio_error::ok : hal::sdio_error::bus_error;
}

hal::sdio_error stm32_sd_spi::bringup() noexcept
{
    if (m_env.clocks != nullptr)
    {
        [[maybe_unused]] const std::int32_t g_rc =
            m_env.clocks->enable_peripheral(clock_token_gpio(m_desc.port));
        [[maybe_unused]] const std::int32_t s_rc =
            m_env.clocks->enable_peripheral(clock_token_spi(m_desc.spi));
    }

    hal::gpio_config af{};
    af.port = m_desc.port;
    af.mode = hal::pin_mode::alternate_function;
    af.speed = hal::output_speed::very_high;
    af.pull = hal::pull_mode::up;
    af.alternate_function = m_desc.af;

    af.pin = m_desc.sck_pin;
    if (m_gpio.configure(af, false) != hal::error::k_ok)
    {
        return hal::sdio_error::bus_error;
    }
    af.pin = m_desc.miso_pin;
    if (m_gpio.configure(af, false) != hal::error::k_ok)
    {
        return hal::sdio_error::bus_error;
    }
    af.pin = m_desc.mosi_pin;
    if (m_gpio.configure(af, false) != hal::error::k_ok)
    {
        return hal::sdio_error::bus_error;
    }

    hal::gpio_config cs{};
    cs.port = m_desc.port;
    cs.pin = m_desc.cs_pin;
    cs.mode = hal::pin_mode::output;
    cs.speed = hal::output_speed::very_high;
    cs.pull = hal::pull_mode::up;
    cs.output_type = hal::gpio_output_type::push_pull;
    if (m_gpio.configure(cs, false) != hal::error::k_ok)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_gpio.set(m_desc.port, m_desc.cs_pin) != hal::error::k_ok)
    {
        return hal::sdio_error::bus_error;
    }

    return hal::sdio_error::ok;
}

void stm32_sd_spi::select() noexcept
{
    [[maybe_unused]] const std::int32_t rc = m_gpio.clear(m_desc.port, m_desc.cs_pin);
}

void stm32_sd_spi::deselect() noexcept
{
    [[maybe_unused]] const std::int32_t rc = m_gpio.set(m_desc.port, m_desc.cs_pin);
}

void stm32_sd_spi::idle_clocks(std::uint32_t n) noexcept
{
    for (std::uint32_t i = 0U; i < n; ++i)
    {
        [[maybe_unused]] const std::uint8_t dummy = m_spi.transfer_byte(m_desc.spi, 0xFFU);
    }
}

std::uint8_t stm32_sd_spi::transfer(std::uint8_t tx) noexcept
{
    return m_spi.transfer_byte(m_desc.spi, tx);
}

hal::sdio_error stm32_sd_spi::set_init_clock() noexcept
{
    return configure_spi(m_desc.init_prescaler);
}

hal::sdio_error stm32_sd_spi::set_data_clock() noexcept
{
    return configure_spi(m_desc.data_prescaler);
}

void stm32_sd_spi::settle_after_power() noexcept
{
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
}

} // namespace hephaestus::drivers
