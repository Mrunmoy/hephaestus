// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file soc_env.hpp
/// @brief Zynq-7000 environment singletons delegating IRQ policy to hal::irq_adapter_*.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::soc
{

/// @brief Return the static Zynq-7000 environment (bus, irq_adapter, SLCR, A9 cache ops).
[[nodiscard]] core::environment& env() noexcept;

/// @brief Return the static Zynq-7000 SLCR clock-gate instance.
[[nodiscard]] drivers::zynq_slcr_clock_gate& slcr_gate() noexcept;

} // namespace hephaestus::soc
