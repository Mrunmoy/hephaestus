// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file soc_env.hpp
/// @brief STM32F207 bare-metal platform environment singletons for HAL wrappers.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/drivers/gpio_driver.hpp"
#include "hephaestus/drivers/spi_driver.hpp"
#include "hephaestus/drivers/usb_dwc2.hpp"

namespace hephaestus::soc
{

/// @brief Return the static bare-metal environment (bus, PRIMASK guard, NVIC, barrier cache).
[[nodiscard]] core::environment& env() noexcept;

/// @brief Return the static STM32F207 RCC clock-gate instance.
[[nodiscard]] drivers::stm32_rcc_clock_gate& rcc_gate() noexcept;

/// @brief Return the shared STM32F207 DMA controller driver instance.
[[nodiscard]] drivers::stm32_dma_v2& dma_driver() noexcept;

/// @brief Return the shared STM32F207 GPIO driver instance.
[[nodiscard]] drivers::stm32_gpio_driver& gpio_driver() noexcept;

/// @brief Return the shared STM32F207 SPI driver instance.
[[nodiscard]] drivers::stm32_spi& spi_driver() noexcept;

/// @brief Return the shared STM32F207 OTG_FS DWC2 USB device driver instance.
[[nodiscard]] drivers::dwc2_device& usb_device_driver() noexcept;

} // namespace hephaestus::soc
