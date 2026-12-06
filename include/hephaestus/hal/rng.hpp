// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file rng.hpp
/// @brief Hardware random number generator.

#include "hephaestus/hal/error.hpp"

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Initialize rng.
/// @return k_ok on success, or a negative error code.
// ── read ─────────────────────────────────────────────────────
[[nodiscard]] std::int32_t rng_init();
/// @brief Read rng.
/// @param value Output value.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] std::int32_t rng_read(std::uint32_t& value);
/// @brief Turn the random-number generator off.
void rng_deinit();

} // namespace hal
} // namespace hephaestus
