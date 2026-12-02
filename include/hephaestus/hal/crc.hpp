// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file crc.hpp
/// @brief CRC calculation.

#include <cstdint>

#include "hephaestus/hal/error.hpp"

namespace hephaestus
{
namespace hal
{
/// @brief Initialize crc.
/// @return k_ok on success, or a negative error code.
// ── compute ──────────────────────────────────────────────────
[[nodiscard]] std::int32_t crc_init();
/// @brief Reset crc.
void crc_reset();
/// @brief Fold bytes into the running CRC.
/// @param data Byte buffer.
/// @return The checksum.
[[nodiscard]] std::uint32_t crc_accumulate(std::uint32_t data);
/// @brief Compute crc.
/// @param data Byte buffer.
/// @param length Number of bytes.
/// @return The checksum.
[[nodiscard]] std::uint32_t crc_compute(const std::uint32_t* data, std::uint32_t length);
/// @brief Turn the CRC unit off.
void crc_deinit();

} // namespace hal
} // namespace hephaestus
