// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gpio_driver.hpp
/// @brief Dependency-injected GPIO drivers for STM32F2/F4/H7 and Zynq-7000 MIO/EMIO.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"

#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 GPIO ───────────────────────────────────────────────
struct stm32_gpio_descriptor
{
    std::uintptr_t base{0U};
    std::uint32_t port_stride{0x400U};
    std::uint8_t port_count{9U};
};

extern const stm32_gpio_descriptor k_stm32f207_gpio_desc;
extern const stm32_gpio_descriptor k_stm32f407_gpio_desc;
extern const stm32_gpio_descriptor k_stm32f746_gpio_desc;
extern const stm32_gpio_descriptor k_stm32h743_gpio_desc;

/// @brief Portable STM32 GPIO driver (RM0033 §7, RM0090 §8, RM0433 §11).
class stm32_gpio_driver
{
public:
    stm32_gpio_driver(const stm32_gpio_descriptor& desc, core::environment& env,
                      core::ownership_registry* ownership = nullptr,
                      std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t configure(const hal::gpio_config& config,
                                         bool enable_clock = true) noexcept;
    [[nodiscard]] std::int32_t set(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t clear(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t toggle(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t read(hal::gpio_port port, std::uint8_t pin, bool& out_high) noexcept;
    [[nodiscard]] std::int32_t reset_pin(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t release_pin(hal::gpio_port port, std::uint8_t pin) noexcept;

private:
    [[nodiscard]] std::int32_t validate_port_pin(hal::gpio_port port,
                                                 std::uint8_t pin) const noexcept;
    [[nodiscard]] std::int32_t acquire_or_verify_pin(hal::gpio_port port,
                                                     std::uint8_t pin) noexcept;
    [[nodiscard]] std::uintptr_t port_base(hal::gpio_port port) const noexcept;

    const stm32_gpio_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
};

// ── Zynq-7000 MIO/EMIO GPIO ──────────────────────────────────
struct zynq_gpio_descriptor
{
    std::uintptr_t base{0xE000A000U};
    std::uint8_t mio_count{54U};
    std::uint8_t emio_count{64U};
    bool allow_emio{false};
};

extern const zynq_gpio_descriptor k_zynq7000_mio_gpio_desc;
extern const zynq_gpio_descriptor k_zynq7000_full_gpio_desc;

/// @brief Portable Zynq-7000 PS GPIO driver using hardware-atomic MASK_DATA writes (UG585 B.19).
class zynq_gpio_driver
{
public:
    zynq_gpio_driver(const zynq_gpio_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t configure(const hal::gpio_config& config,
                                         bool enable_clock = false) noexcept;
    [[nodiscard]] std::int32_t set(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t clear(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t toggle(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t read(hal::gpio_port port, std::uint8_t pin, bool& out_high) noexcept;
    [[nodiscard]] std::int32_t reset_pin(hal::gpio_port port, std::uint8_t pin) noexcept;
    [[nodiscard]] std::int32_t release_pin(hal::gpio_port port, std::uint8_t pin) noexcept;

private:
    [[nodiscard]] std::int32_t resolve_pin(hal::gpio_port port, std::uint8_t pin,
                                           std::uint8_t& out_bank, std::uint8_t& out_bit,
                                           std::size_t& out_slot) const noexcept;
    [[nodiscard]] std::int32_t acquire_or_verify_slot(std::size_t slot) noexcept;
    [[nodiscard]] std::int32_t write_masked_bit(std::uint8_t bank, std::uint8_t bit,
                                                bool value) noexcept;

    const zynq_gpio_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
};

} // namespace hephaestus::drivers
