// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 stub: not brought up in the first H743 target drop.
// Zynq-7000 CRC stub.
//
// The Zynq PS does not have a dedicated hardware CRC unit.
// This stub satisfies the linker for cross-compilation.

#include "hephaestus/hal/crc.hpp"

#include "hephaestus/hal/error.hpp"

namespace hephaestus
{
namespace hal
{
// ── compute ──────────────────────────────────────────────────
std::int32_t crc_init()
{
    return ::hephaestus::hal::error::k_no_sys;
}

void crc_reset()
{
    // No-op on Zynq
}

std::uint32_t crc_accumulate(std::uint32_t /* data */)
{
    return 0;
}

std::uint32_t crc_compute(const std::uint32_t* /* data */, std::uint32_t /* length */)
{
    return 0;
}

void crc_deinit()
{
    // No-op on Zynq
}
} // namespace hal
} // namespace hephaestus
