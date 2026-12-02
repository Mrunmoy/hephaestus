// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file cache_a9.hpp
/// @brief Privileged Cortex-A9 D-cache maintenance by VA (PoC).
///
/// These helpers issue CP15 ops and are not USR-safe. They preserve the
/// existing GEM DMA coherency contract: 32-byte line align, cover the full
/// byte range, DSB after the loop. L2 (PL310) is reached only insofar as
/// DCCMVAC/DCIMVAC to PoC already did under the prior inline GEM code.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Clean D-cache lines covering [addr, addr+size) to Point of Coherency.
void cache_clean_data(std::uint32_t addr, std::uint32_t size);

/// @brief Invalidate D-cache lines covering [addr, addr+size).
void cache_invalidate_data(std::uint32_t addr, std::uint32_t size);
} // namespace hal
} // namespace hephaestus
