// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock SPI implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/spi.cpp at link time.

#include "hephaestus/hal/spi.hpp"
#include "mock_registers.hpp"

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint8_t k_spi_count = 3;

bool is_valid_spi_id(spi_id id)
{
    return static_cast<std::uint8_t>(id) < k_spi_count;
}
} // namespace

void spi_init(const spi_config& config)
{
    if (!is_valid_spi_id(config.id))
    {
        return;
    }

    ::hephaestus::test::g_spi_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        static_cast<std::uint8_t>(config.mode),
        static_cast<std::uint8_t>(config.prescaler),
        static_cast<std::uint8_t>(config.data_size),
        static_cast<std::uint8_t>(config.bit_order),
        config.master,
        config.software_nss,
    });
}

void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data, std::size_t length)
{
    if (!is_valid_spi_id(id) || length == 0)
    {
        return;
    }

    ::hephaestus::test::g_spi_transfer_calls.push_back({
        static_cast<std::uint8_t>(id),
        length,
        tx_data != nullptr,
        rx_data != nullptr,
    });

    // Fill rx_data from injectable buffer
    if (rx_data)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            if (::hephaestus::test::g_spi_rx_read_pos < ::hephaestus::test::g_spi_rx_data.size())
            {
                rx_data[i] =
                    ::hephaestus::test::g_spi_rx_data[::hephaestus::test::g_spi_rx_read_pos++];
            }
            else
            {
                rx_data[i] = 0;
            }
        }
    }
}

std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte)
{
    if (!is_valid_spi_id(id))
    {
        return 0;
    }

    std::uint8_t rx = 0;
    spi_transfer(id, &tx_byte, &rx, 1);
    return rx;
}

void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg)
{
    if (!is_valid_spi_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }

    ::hephaestus::test::g_spi_transfer_calls.push_back({
        static_cast<std::uint8_t>(id),
        length,
        tx_data != nullptr,
        rx_data != nullptr,
    });

    ++::hephaestus::test::g_spi_async_count;
    ::hephaestus::test::g_spi_async_callback = reinterpret_cast<void*>(callback);
    ::hephaestus::test::g_spi_async_arg = arg;

    // Fill rx_data from injectable buffer
    if (rx_data)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            if (::hephaestus::test::g_spi_rx_read_pos < ::hephaestus::test::g_spi_rx_data.size())
            {
                rx_data[i] =
                    ::hephaestus::test::g_spi_rx_data[::hephaestus::test::g_spi_rx_read_pos++];
            }
            else
            {
                rx_data[i] = 0;
            }
        }
    }

    // Immediately invoke callback to simulate completion
    if (callback)
    {
        callback(arg);
    }
}

std::int32_t spi_transfer_dma(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                              std::size_t length, std::uint32_t timeout_loops)
{
    if (!is_valid_spi_id(id) || length == 0 || timeout_loops == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    ::hephaestus::test::g_spi_dma_transfer_calls.push_back({
        static_cast<std::uint8_t>(id),
        length,
        tx_data != nullptr,
        rx_data != nullptr,
        timeout_loops,
    });
    ++::hephaestus::test::g_spi_dma_count;

    if (rx_data)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            if (::hephaestus::test::g_spi_rx_read_pos < ::hephaestus::test::g_spi_rx_data.size())
            {
                rx_data[i] =
                    ::hephaestus::test::g_spi_rx_data[::hephaestus::test::g_spi_rx_read_pos++];
            }
            else
            {
                rx_data[i] = 0;
            }
        }
    }

    return ::hephaestus::test::g_spi_dma_status;
}

void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    ::hephaestus::test::g_spi_slave_rx_enable_calls.push_back({static_cast<std::uint8_t>(id)});
    ::hephaestus::test::g_spi_slave_rx_callback = reinterpret_cast<void*>(callback);
    ::hephaestus::test::g_spi_slave_rx_arg = arg;
    ::hephaestus::test::g_spi_slave_rx_active = true;
}

void spi_slave_rx_interrupt_disable(spi_id id)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    ++::hephaestus::test::g_spi_slave_rx_disable_count;
    ::hephaestus::test::g_spi_slave_rx_callback = nullptr;
    ::hephaestus::test::g_spi_slave_rx_arg = nullptr;
    ::hephaestus::test::g_spi_slave_rx_active = false;
}

void spi_slave_set_tx_byte(spi_id id, std::uint8_t value)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    ::hephaestus::test::g_spi_slave_set_tx_bytes.push_back(value);
}
} // namespace hal
} // namespace hephaestus
