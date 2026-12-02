// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file platform_clock.hpp
/// @brief Minimal platform clock contract for Hephaestus drivers.
/// @note Definitions are supplied by the consuming environment (Elysium startup
///       / board bring-up). Hephaestus does not link startup.

#include <cstdint>

// Global clock variables set by the platform at boot.
// system_core_clock follows the CMSIS convention.
// ── clocks ───────────────────────────────────────────────────
extern "C"
{
    extern std::uint32_t system_core_clock;
    extern std::uint32_t g_apb1_clock;
    extern std::uint32_t g_apb2_clock;
}
