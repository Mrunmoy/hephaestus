// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 hardware CRC-32 calculation unit driver.
//
// The CRC unit uses polynomial 0x04C11DB7 (CRC-32/MPEG-2) with an initial
// value of 0xFFFFFFFF.  No input/output bit reversal, no final XOR.
//
// Writes to DR feed 32-bit words into the CRC engine; reads from DR return
// the accumulated CRC.  Writing 1 to CR.RESET resets the accumulator to
// 0xFFFFFFFF (self-clearing bit).

#include "hephaestus/hal/crc.hpp"

#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

namespace
{
constexpr std::uint32_t k_crc_base = 0x40023000;

// Register offsets
constexpr std::uint32_t k_crc_dr = 0x00; // Data register
constexpr std::uint32_t k_crc_cr = 0x08; // Control register

// CR bits
constexpr std::uint32_t k_cr_reset = (1U << 0);

volatile std::uint32_t& reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_crc_base + offset);
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── compute ──────────────────────────────────────────────────
std::int32_t crc_init()
{
    rcc_enable_crc_clock();
    reg(k_crc_cr) = k_cr_reset;
    return ::hephaestus::hal::error::k_ok;
}

void crc_reset()
{
    reg(k_crc_cr) = k_cr_reset;
}

std::uint32_t crc_accumulate(std::uint32_t data)
{
    reg(k_crc_dr) = data;
    return reg(k_crc_dr);
}

std::uint32_t crc_compute(const std::uint32_t* data, std::uint32_t length)
{
    reg(k_crc_cr) = k_cr_reset;

    for (std::uint32_t i = 0; i < length; ++i)
    {
        reg(k_crc_dr) = data[i];
    }

    return reg(k_crc_dr);
}

void crc_deinit()
{
    rcc_disable_crc_clock();
}
} // namespace hal
} // namespace hephaestus
