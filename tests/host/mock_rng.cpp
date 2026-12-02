// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock RNG implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/rng.cpp at link time.

#include "hephaestus/hal/rng.hpp"
#include "mock_registers.hpp"

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
std::int32_t rng_init()
{
    ++::hephaestus::test::g_rng_init_count;
    return ::hephaestus::test::g_rng_init_return_code;
}

std::int32_t rng_read(std::uint32_t& value)
{
    ++::hephaestus::test::g_rng_read_count;

    if (::hephaestus::test::g_rng_read_return_code != 0)
    {
        return ::hephaestus::test::g_rng_read_return_code;
    }

    if (::hephaestus::test::g_rng_read_pos < ::hephaestus::test::g_rng_values.size())
    {
        value = ::hephaestus::test::g_rng_values[::hephaestus::test::g_rng_read_pos++];
    }
    else
    {
        value = 0;
    }

    return 0; // k_ok
}

void rng_deinit()
{
    ++::hephaestus::test::g_rng_deinit_count;
}
} // namespace hal
} // namespace hephaestus
