// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file soc_env.hpp
/// @brief Zynq-7000 environment and SoC singleton adapters.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/usb_chipidea.hpp"

namespace hephaestus::soc
{

/// @brief Return the static Zynq-7000 environment (bus, irq_adapter, SLCR, A9 cache ops).
[[nodiscard]] core::environment& env() noexcept;

/// @brief Return the static Zynq-7000 SLCR clock-gate instance.
[[nodiscard]] drivers::zynq_slcr_clock_gate& slcr_gate() noexcept;

/// @brief Return the shared Zynq-7000 ChipIdea board/SLCR/PHY hooks.
[[nodiscard]] drivers::chipidea_board_hooks& usb_board_hooks() noexcept;

/// @brief Return the shared Zynq-7000 ChipIdea USB device driver singleton.
[[nodiscard]] drivers::chipidea_device& usb_device_driver() noexcept;

} // namespace hephaestus::soc
