// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 RNG stub.
//
// The Zynq PS does not have a hardware random number generator.
// This stub satisfies the linker for cross-compilation.

#include "hephaestus/hal/rng.hpp"

#include "hephaestus/hal/error.hpp"

namespace hephaestus
{
namespace hal
{
// ── read ─────────────────────────────────────────────────────
std::int32_t rng_init()
{
    return ::hephaestus::hal::error::k_no_sys;
}

std::int32_t rng_read(std::uint32_t& /* value */)
{
    return ::hephaestus::hal::error::k_no_sys;
}

void rng_deinit()
{
    // No-op on Zynq
}
} // namespace hal
} // namespace hephaestus
