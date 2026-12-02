// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/clock_us.hpp"

// ── file-local ───────────────────────────────────────────────
namespace
{
std::uint32_t g_us = 0;
}

namespace hephaestus
{
namespace hal
{
void clock_us_init()
{
    g_us = 0;
}

std::uint32_t clock_us()
{
    g_us += 25;
    return g_us;
}

} // namespace hal
} // namespace hephaestus
