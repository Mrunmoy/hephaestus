// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 SPI stub
//
// The Zynq PS has SPI0/SPI1 controllers but they are not used
// in the current PYNQ-Z2 port. All functions are no-ops.

#include "hephaestus/hal/spi.hpp"

namespace hephaestus
{
namespace hal
{
void spi_init(const spi_config& /* config */) {}

void spi_transfer(spi_id /* id */, const std::uint8_t* /* tx_data */, std::uint8_t* /* rx_data */,
                  std::size_t /* length */)
{
}

std::uint8_t spi_transfer_byte(spi_id /* id */, std::uint8_t /* tx_byte */)
{
    return 0;
}

void spi_transfer_async(spi_id /* id */, const std::uint8_t* /* tx_data */,
                        std::uint8_t* /* rx_data */, std::size_t /* length */,
                        spi_callback_fn /* callback */, void* /* arg */)
{
}

// ── dma ──────────────────────────────────────────────────────
std::int32_t spi_transfer_dma(spi_id /* id */, const std::uint8_t* /* tx_data */,
                              std::uint8_t* /* rx_data */, std::size_t /* length */,
                              std::uint32_t /* timeout_ms */)
{
    return ::hephaestus::hal::error::k_no_sys;
}

void spi_slave_rx_interrupt_enable(spi_id /* id */, spi_slave_rx_callback_fn /* callback */,
                                   void* /* arg */)
{
}

void spi_slave_rx_interrupt_disable(spi_id /* id */) {}

void spi_slave_set_tx_byte(spi_id /* id */, std::uint8_t /* value */) {}
} // namespace hal
} // namespace hephaestus
