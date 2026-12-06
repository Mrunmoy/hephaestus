// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sd_spi.hpp"

#include "hephaestus/hal/sd_host.hpp"

namespace
{
class stub_sd_spi_host final : public ::hephaestus::hal::sd_spi_host
{
public:
    void select() noexcept override {}
    void deselect() noexcept override {}
    void idle_clocks(std::uint32_t) noexcept override {}
    [[nodiscard]] std::uint8_t transfer(std::uint8_t tx) noexcept override
    {
        return tx;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error set_init_clock() noexcept override
    {
        return ::hephaestus::hal::sdio_error::unsupported;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error set_data_clock() noexcept override
    {
        return ::hephaestus::hal::sdio_error::unsupported;
    }
    void settle_after_power() noexcept override {}
};

stub_sd_spi_host g_host{};
} // namespace

namespace hephaestus::hal
{
sdio_error sd_spi_hw_bringup() noexcept
{
    return sdio_error::unsupported;
}

sd_spi_host& sd_spi_hw_host() noexcept
{
    return g_host;
}
} // namespace hephaestus::hal
