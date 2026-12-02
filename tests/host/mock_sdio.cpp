// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock SDIO implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/sdio.cpp at link time.

#include "hephaestus/hal/sdio.hpp"
#include "mock_registers.hpp"

#include <algorithm>
#include <cstring>

namespace hephaestus
{
namespace hal
{
sdio_error sdio_init()
{
    ++::hephaestus::test::g_sdio_init_count;
    return static_cast<sdio_error>(::hephaestus::test::g_sdio_init_return_code);
}

void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    ::hephaestus::test::g_sdio_transfer_mode = static_cast<std::uint8_t>(mode);
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return static_cast<sdio_transfer_mode>(::hephaestus::test::g_sdio_transfer_mode);
}

std::uint32_t sdio_dma_fallback_count()
{
    return ::hephaestus::test::g_sdio_dma_fallback_count;
}

// ── file-local ───────────────────────────────────────────────
namespace
{
void note_dma_fallback()
{
    if (::hephaestus::test::g_sdio_transfer_mode ==
            static_cast<std::uint8_t>(sdio_transfer_mode::dma) &&
        ::hephaestus::test::g_sdio_dma_fail_once)
    {
        ++::hephaestus::test::g_sdio_dma_fallback_count;
        ::hephaestus::test::g_sdio_dma_fail_once = false;
    }
}
} // namespace

sdio_error sdio_read_block(std::uint32_t block, std::uint8_t* buf)
{
    ::hephaestus::test::g_sdio_read_block_calls.push_back({block});
    note_dma_fallback();

    if (::hephaestus::test::g_sdio_read_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sdio_read_status);
    }

    // Fill buf from injectable read data (up to 512 bytes)
    if (buf && !::hephaestus::test::g_sdio_read_data.empty())
    {
        std::size_t to_copy =
            std::min(::hephaestus::test::g_sdio_read_data.size(), static_cast<std::size_t>(512));
        std::memcpy(buf, ::hephaestus::test::g_sdio_read_data.data(), to_copy);
    }

    return sdio_error::ok;
}

sdio_error sdio_write_block(std::uint32_t block, const std::uint8_t* /*buf*/)
{
    ::hephaestus::test::g_sdio_write_block_calls.push_back({block});
    note_dma_fallback();

    if (::hephaestus::test::g_sdio_write_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sdio_write_status);
    }

    return sdio_error::ok;
}

sdio_error sdio_read_blocks(std::uint32_t block, std::uint8_t* buf, std::uint32_t count)
{
    ::hephaestus::test::g_sdio_read_blocks_calls.push_back({block, count});

    if (::hephaestus::test::g_sdio_read_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sdio_read_status);
    }

    if (buf && !::hephaestus::test::g_sdio_read_data.empty())
    {
        std::size_t to_copy = std::min(::hephaestus::test::g_sdio_read_data.size(),
                                       static_cast<std::size_t>(512 * count));
        std::memcpy(buf, ::hephaestus::test::g_sdio_read_data.data(), to_copy);
    }

    return sdio_error::ok;
}

sdio_error sdio_write_blocks(std::uint32_t block, const std::uint8_t* /*buf*/, std::uint32_t count)
{
    ::hephaestus::test::g_sdio_write_blocks_calls.push_back({block, count});

    if (::hephaestus::test::g_sdio_write_status != 0)
    {
        return static_cast<sdio_error>(::hephaestus::test::g_sdio_write_status);
    }

    return sdio_error::ok;
}

sdio_error sdio_get_card_info(sdio_card_info& info)
{
    ++::hephaestus::test::g_sdio_get_card_info_count;
    info.rca = ::hephaestus::test::g_sdio_rca;
    info.block_count = ::hephaestus::test::g_sdio_block_count;
    info.block_size = ::hephaestus::test::g_sdio_block_size;
    info.high_capacity = ::hephaestus::test::g_sdio_high_capacity;
    return sdio_error::ok;
}

bool sdio_is_card_present()
{
    return ::hephaestus::test::g_sdio_card_present;
}

} // namespace hal
} // namespace hephaestus
