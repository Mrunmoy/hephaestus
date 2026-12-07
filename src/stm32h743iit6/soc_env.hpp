// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file soc_env.hpp
/// @brief STM32H743 bare-metal platform environment singletons for HAL wrappers.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/bdma_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/drivers/usb_dwc2.hpp"

namespace hephaestus::soc
{

/// @brief Return the static bare-metal environment (bus, PRIMASK guard, NVIC, M7 D-cache ops).
[[nodiscard]] core::environment& env() noexcept;

/// @brief Return the static STM32H743 RCC clock-gate instance.
[[nodiscard]] drivers::stm32_rcc_clock_gate& rcc_gate() noexcept;

[[nodiscard]] drivers::stm32_dma_v2& dma_driver() noexcept;

[[nodiscard]] drivers::stm32h7_bdma& bdma_driver() noexcept;

/// @brief Enable external VDD33USB (PWR_CR3.USB33DEN), USB2_OTG_FS clock/reset, and PA11/PA12 AF10.
void prepare_usb2_fs_phy_and_pins(core::mmio_bus& bus) noexcept;

/// @brief Return the shared STM32H743 USB2 OTG_FS DWC2 device driver instance.
[[nodiscard]] drivers::dwc2_device& usb_device_driver() noexcept;

} // namespace hephaestus::soc
