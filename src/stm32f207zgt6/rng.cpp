// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F4 True Random Number Generator (TRNG) driver.
//
// The RNG uses analog noise sources to produce 32-bit random numbers.
// It requires PLL48CLK (48 MHz) as its clock source, gated via RCC AHB2ENR.
//
// Per RM0090 section 24.3.4: the first random number generated after
// setting the RNGEN bit should not be used (seed initialization).

#include "hephaestus/hal/rng.hpp"

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace
{
constexpr std::uint32_t k_rng_base = 0x50060800;

// Register offsets
constexpr std::uint32_t k_rng_cr = 0x00; // Control register
constexpr std::uint32_t k_rng_sr = 0x04; // Status register
constexpr std::uint32_t k_rng_dr = 0x08; // Data register

// CR bits
constexpr std::uint32_t k_cr_rngen = (1U << 2); // RNG enable

// SR bits
constexpr std::uint32_t k_sr_drdy = (1U << 0); // Data ready
constexpr std::uint32_t k_sr_cecs = (1U << 1); // Clock error current status
constexpr std::uint32_t k_sr_secs = (1U << 2); // Seed error current status

// Timeout for DRDY polling (iteration count)
constexpr std::uint32_t k_drdy_timeout = 1000000;

volatile std::uint32_t& reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rng_base + offset);
}

// Read-and-discard helper for volatile registers (avoids -Werror on unused-result).
void read_discard(std::uint32_t offset)
{
    [[maybe_unused]] volatile std::uint32_t discard = reg(offset);
}

// Wait for DRDY with timeout, check for errors.
std::int32_t wait_drdy()
{
    for (std::uint32_t i = 0; i < k_drdy_timeout; ++i)
    {
        std::uint32_t sr = reg(k_rng_sr);

        if ((sr & k_sr_cecs) != 0 || (sr & k_sr_secs) != 0)
        {
            return ::hephaestus::hal::error::k_io;
        }

        if ((sr & k_sr_drdy) != 0)
        {
            return ::hephaestus::hal::error::k_ok;
        }
    }

    return ::hephaestus::hal::error::k_timed_out;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── read ─────────────────────────────────────────────────────
std::int32_t rng_init()
{
    // Enable the RNG peripheral
    reg(k_rng_cr) |= k_cr_rngen;

    // Discard first random number (seed initialization, per RM0090 24.3.4)
    std::int32_t status = wait_drdy();
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }
    read_discard(k_rng_dr);

    return ::hephaestus::hal::error::k_ok;
}

std::int32_t rng_read(std::uint32_t& value)
{
    std::int32_t status = wait_drdy();
    if (status != ::hephaestus::hal::error::k_ok)
    {
        return status;
    }

    // Final error check before reading
    std::uint32_t sr = reg(k_rng_sr);
    if ((sr & (k_sr_cecs | k_sr_secs)) != 0)
    {
        return ::hephaestus::hal::error::k_io;
    }

    value = reg(k_rng_dr);
    return ::hephaestus::hal::error::k_ok;
}

void rng_deinit()
{
    reg(k_rng_cr) &= ~k_cr_rngen;
}
} // namespace hal
} // namespace hephaestus
