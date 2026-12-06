// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F4 SPI-mode SD host pipe + public façade.
// Card protocol lives in elysium::sd (storage/sd).
// SPI1 AF: PA5 SCK, PA6 MISO, PA7 MOSI (AF5). CS: PA4 GPIO active-low.

#include "hephaestus/hal/sd_spi.hpp"

#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "hephaestus/hal/spi.hpp"

#include <cstdint>

namespace
{
constexpr ::hephaestus::hal::spi_id k_spi = ::hephaestus::hal::spi_id::spi1;
constexpr ::hephaestus::hal::gpio_port k_port = ::hephaestus::hal::gpio_port::A;
constexpr std::uint8_t k_cs_pin = 4;
constexpr std::uint8_t k_sck_pin = 5;
constexpr std::uint8_t k_miso_pin = 6;
constexpr std::uint8_t k_mosi_pin = 7;

void configure_spi(::hephaestus::hal::spi_baud_prescaler prescaler)
{
    ::hephaestus::hal::spi_config cfg{};
    cfg.id = k_spi;
    cfg.mode = ::hephaestus::hal::spi_mode::mode0;
    cfg.prescaler = prescaler;
    cfg.data_size = ::hephaestus::hal::spi_data_size::bits8;
    cfg.bit_order = ::hephaestus::hal::spi_bit_order::msb_first;
    cfg.master = true;
    cfg.software_nss = true;
    ::hephaestus::hal::spi_init(cfg);
}

void init_pins()
{
    ::hephaestus::hal::rcc_enable_gpio_clock(k_port);
    ::hephaestus::hal::rcc_enable_spi_clock(k_spi);

    static ::hephaestus::hal::gpio_config af{};
    af.port = k_port;
    af.mode = ::hephaestus::hal::pin_mode::alternate_function;
    af.speed = ::hephaestus::hal::output_speed::very_high;
    af.pull = ::hephaestus::hal::pull_mode::up;
    af.alternate_function = 5;

    af.pin = k_sck_pin;
    ::hephaestus::hal::gpio_init(af);
    af.pin = k_miso_pin;
    ::hephaestus::hal::gpio_init(af);
    af.pin = k_mosi_pin;
    ::hephaestus::hal::gpio_init(af);

    static ::hephaestus::hal::gpio_config cs{};
    cs.port = k_port;
    cs.pin = k_cs_pin;
    cs.mode = ::hephaestus::hal::pin_mode::output;
    cs.speed = ::hephaestus::hal::output_speed::very_high;
    cs.pull = ::hephaestus::hal::pull_mode::up;
    cs.output_type = ::hephaestus::hal::gpio_output_type::push_pull;
    ::hephaestus::hal::gpio_init(cs);
    ::hephaestus::hal::gpio_set(k_port, k_cs_pin);
}

class f407_sd_spi_host final : public ::hephaestus::hal::sd_spi_host
{
public:
    void select() noexcept override
    {
        ::hephaestus::hal::gpio_clear(k_port, k_cs_pin);
    }

    void deselect() noexcept override
    {
        ::hephaestus::hal::gpio_set(k_port, k_cs_pin);
    }

    void idle_clocks(const std::uint32_t n) noexcept override
    {
        for (std::uint32_t i = 0; i < n; ++i)
        {
            [[maybe_unused]] const std::uint8_t dummy =
                ::hephaestus::hal::spi_transfer_byte(k_spi, 0xFF);
        }
    }

    [[nodiscard]] std::uint8_t transfer(const std::uint8_t tx) noexcept override
    {
        return ::hephaestus::hal::spi_transfer_byte(k_spi, tx);
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error set_init_clock() noexcept override
    {
        // APB2 ~84 MHz: Div256 -> ~328 kHz for init.
        configure_spi(::hephaestus::hal::spi_baud_prescaler::div256);
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error set_data_clock() noexcept override
    {
        // Div8 -> ~10.5 MHz for data.
        configure_spi(::hephaestus::hal::spi_baud_prescaler::div8);
        return ::hephaestus::hal::sdio_error::ok;
    }

    void settle_after_power() noexcept override
    {
        for (volatile std::uint32_t i = 0; i < 200000;)
        {
            i = i + 1;
        }
    }
};

f407_sd_spi_host g_host{};

} // namespace

namespace hephaestus
{
namespace hal
{
sdio_error sd_spi_hw_bringup() noexcept
{
    init_pins();
    return sdio_error::ok;
}

sd_spi_host& sd_spi_hw_host() noexcept
{
    return g_host;
}

} // namespace hal
} // namespace hephaestus
