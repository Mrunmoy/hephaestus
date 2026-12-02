// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock SPI SD implementation for host-side testing.

#include "hephaestus/hal/sd_spi.hpp"
#include "mock_registers.hpp"

#include <algorithm>
#include <cstring>

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
sdio_error sd_spi_init()
{
    ++::hephaestus::test::g_sd_spi_init_count;
    return static_cast<sdio_error>(::hephaestus::test::g_sd_spi_init_return_code);
}

sdio_error sd_spi_read_block(std::uint32_t block, std::uint8_t* buf)
{
    ::hephaestus::test::g_sd_spi_read_block_calls.push_back({block});

    if (::hephaestus::test::g_sd_spi_read_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sd_spi_read_status);
    }

    if (buf && !::hephaestus::test::g_sd_spi_read_data.empty())
    {
        std::size_t to_copy =
            std::min(::hephaestus::test::g_sd_spi_read_data.size(), static_cast<std::size_t>(512));
        std::memcpy(buf, ::hephaestus::test::g_sd_spi_read_data.data(), to_copy);
    }

    return sdio_error::ok;
}

sdio_error sd_spi_write_block(std::uint32_t block, const std::uint8_t* /*buf*/)
{
    ::hephaestus::test::g_sd_spi_write_block_calls.push_back({block});

    if (::hephaestus::test::g_sd_spi_write_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sd_spi_write_status);
    }

    return sdio_error::ok;
}

sdio_error sd_spi_read_blocks(std::uint32_t block, std::uint8_t* buf, std::uint32_t count)
{
    ::hephaestus::test::g_sd_spi_read_blocks_calls.push_back({block, count});

    if (::hephaestus::test::g_sd_spi_read_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sd_spi_read_status);
    }

    if (buf && !::hephaestus::test::g_sd_spi_read_data.empty())
    {
        std::size_t to_copy = std::min(::hephaestus::test::g_sd_spi_read_data.size(),
                                       static_cast<std::size_t>(512 * count));
        std::memcpy(buf, ::hephaestus::test::g_sd_spi_read_data.data(), to_copy);
    }

    return sdio_error::ok;
}

sdio_error sd_spi_write_blocks(std::uint32_t block, const std::uint8_t* /*buf*/,
                               std::uint32_t count)
{
    ::hephaestus::test::g_sd_spi_write_blocks_calls.push_back({block, count});

    if (::hephaestus::test::g_sd_spi_write_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sd_spi_write_status);
    }

    return sdio_error::ok;
}

sdio_error sd_spi_get_card_info(sdio_card_info& info)
{
    if (!::hephaestus::test::g_sd_spi_card_present)
    {
        return sdio_error::no_card;
    }
    info.rca = ::hephaestus::test::g_sd_spi_rca;
    info.block_count = ::hephaestus::test::g_sd_spi_block_count;
    info.block_size = ::hephaestus::test::g_sd_spi_block_size;
    info.high_capacity = ::hephaestus::test::g_sd_spi_high_capacity;
    return sdio_error::ok;
}

bool sd_spi_is_card_present()
{
    return ::hephaestus::test::g_sd_spi_card_present;
}

std::uint8_t sd_spi_debug_last_cmd0_r1()
{
    return 0x01;
}

} // namespace hal
} // namespace hephaestus
