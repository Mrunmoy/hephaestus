// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock CRC implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/crc.cpp at link time.

#include "hephaestus/hal/crc.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
std::int32_t crc_init()
{
    ++::hephaestus::test::g_crc_init_count;
    return ::hephaestus::test::g_crc_init_return_code;
}

void crc_reset()
{
    ++::hephaestus::test::g_crc_reset_count;
}

std::uint32_t crc_accumulate(std::uint32_t data)
{
    ::hephaestus::test::g_crc_accumulate_inputs.push_back(data);
    return ::hephaestus::test::g_crc_accumulate_result;
}

std::uint32_t crc_compute(const std::uint32_t* data, std::uint32_t length)
{
    ::hephaestus::test::g_crc_compute_length = length;
    ::hephaestus::test::g_crc_compute_inputs.clear();
    for (std::uint32_t i = 0; i < length; ++i)
    {
        ::hephaestus::test::g_crc_compute_inputs.push_back(data[i]);
    }
    return ::hephaestus::test::g_crc_compute_result;
}

void crc_deinit()
{
    ++::hephaestus::test::g_crc_deinit_count;
}
} // namespace hal
} // namespace hephaestus
