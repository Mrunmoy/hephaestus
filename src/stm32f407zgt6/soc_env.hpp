// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file soc_env.hpp
/// @brief STM32F407 bare-metal platform environment singletons for HAL wrappers.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::soc
{

/// @brief Return the static bare-metal environment (bus, PRIMASK guard, NVIC, barrier cache).
[[nodiscard]] core::environment& env() noexcept;

/// @brief Return the static STM32F407 RCC clock-gate instance.
[[nodiscard]] drivers::stm32_rcc_clock_gate& rcc_gate() noexcept;

} // namespace hephaestus::soc
