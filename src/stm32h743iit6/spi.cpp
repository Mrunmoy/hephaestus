// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/spi.hpp"

#include "hephaestus/drivers/spi_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
hephaestus::drivers::stm32_spi_h7 s_spi{hephaestus::drivers::k_stm32h743_spi_desc,
                                        hephaestus::soc::env(),
                                        &hephaestus::soc::dma_driver(),
                                        nullptr,
                                        hephaestus::core::k_kernel_owner,
                                        &hephaestus::soc::bdma_driver()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_spi_h7>);
} // namespace

namespace hephaestus
{
namespace hal
{

void spi_init(const spi_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.init(config);
}

void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data, std::size_t length)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.transfer(id, tx_data, rx_data, length);
}

std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte)
{
    return s_spi.transfer_byte(id, tx_byte);
}

void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc =
        s_spi.transfer_async(id, tx_data, rx_data, length, callback, arg);
}

std::int32_t spi_transfer_dma(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                              std::size_t length, std::uint32_t timeout_loops)
{
    return s_spi.transfer_dma(id, tx_data, rx_data, length, timeout_loops);
}

void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_rx_interrupt_enable(id, callback, arg);
}

void spi_slave_rx_interrupt_disable(spi_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_rx_interrupt_disable(id);
}

void spi_slave_set_tx_byte(spi_id id, std::uint8_t value)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_set_tx_byte(id, value);
}

} // namespace hal

namespace soc
{
drivers::stm32_spi_h7& spi_driver() noexcept
{
    return s_spi;
}
} // namespace soc
} // namespace hephaestus

extern "C" void spi1_irq_handler()
{
    s_spi.handle_irq(0U);
}
extern "C" void spi2_irq_handler()
{
    s_spi.handle_irq(1U);
}
extern "C" void spi3_irq_handler()
{
    s_spi.handle_irq(2U);
}
extern "C" void spi4_irq_handler()
{
    s_spi.handle_irq(3U);
}
extern "C" void spi5_irq_handler()
{
    s_spi.handle_irq(4U);
}
extern "C" void spi6_irq_handler()
{
    s_spi.handle_irq(5U);
}
