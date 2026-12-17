// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file clock_control.hpp
/// @brief Portable STM32 RCC and Zynq-7000 SLCR clock gating, reset, and frequency query drivers.

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/spi.hpp"
#include "hephaestus/hal/timer.hpp"
#include "hephaestus/hal/uart.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Portable peripheral categories encoded into @ref core::clock_gate tokens.
enum class clock_domain_id : std::uint8_t
{
    gpio = 0U,
    uart = 1U,
    spi = 2U,
    i2c = 3U,
    dma = 4U,
    rng = 5U,
    crc = 6U,
    adc = 7U,
    usb = 8U,
    timer = 9U,
    watchdog = 10U,
    rtc = 11U,
    sdio = 12U,
    gem = 13U,
    qspi = 14U,
    pwr = 15U,
    can = 16U,
    dac = 17U,
    wwdg = 18U,
    eth = 19U,
    syscfg = 20U
};

[[nodiscard]] constexpr std::uint32_t make_clock_token(clock_domain_id domain,
                                                       std::uint8_t instance = 0U) noexcept
{
    return (static_cast<std::uint32_t>(domain) << 8U) | static_cast<std::uint32_t>(instance);
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_gpio(hal::gpio_port port) noexcept
{
    return make_clock_token(clock_domain_id::gpio, static_cast<std::uint8_t>(port));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_uart(hal::uart_id id) noexcept
{
    return make_clock_token(clock_domain_id::uart, static_cast<std::uint8_t>(id));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_spi(hal::spi_id id) noexcept
{
    return make_clock_token(clock_domain_id::spi, static_cast<std::uint8_t>(id));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_i2c(hal::i2c_id id) noexcept
{
    return make_clock_token(clock_domain_id::i2c, static_cast<std::uint8_t>(id));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_dma(hal::dma_controller ctrl) noexcept
{
    return make_clock_token(clock_domain_id::dma, static_cast<std::uint8_t>(ctrl));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_adc(hal::adc_id id) noexcept
{
    return make_clock_token(clock_domain_id::adc, static_cast<std::uint8_t>(id));
}

[[nodiscard]] inline constexpr std::uint32_t clock_token_timer(hal::timer_id id) noexcept
{
    return make_clock_token(clock_domain_id::timer, static_cast<std::uint8_t>(id));
}

/// @brief Instance offset for STM32 timers addressed by number (TIM1, TIM8..TIM14) rather than
///        by @ref hal::timer_id. Keeps TIMn tokens disjoint from the TIM2..TIM7 hal ids.
inline constexpr std::uint8_t k_stm32_tim_number_token_base = 0x20U;

/// @brief Clock token for STM32 TIMn by timer number (1..17). TIM2..TIM7 also have
///        @ref clock_token_timer tokens; both resolve when an RCC table lists them.
[[nodiscard]] inline constexpr std::uint32_t clock_token_stm32_tim(std::uint8_t tim_number) noexcept
{
    return make_clock_token(clock_domain_id::timer,
                            static_cast<std::uint8_t>(k_stm32_tim_number_token_base + tim_number));
}

// ── STM32 RCC descriptor & clock gate ────────────────────────
enum class stm32_bus_clock : std::uint8_t
{
    sysclk = 0U,
    ahb = 1U,
    apb1 = 2U,
    apb1_timer = 3U,
    apb2 = 4U,
    apb2_timer = 5U,
    apb4 = 6U,
    clk48 = 7U
};

/// rstr_offset for a clock enable with no reset bit of its own: reset_peripheral() returns
/// k_no_sys.
inline constexpr std::uint16_t k_stm32_no_reset_register = 0xFFFFU;

struct stm32_clock_entry
{
    std::uint32_t token{0U};
    std::uint16_t enr_offset{0U};
    std::uint16_t rstr_offset{0U};
    std::uint8_t bit{0U};
    stm32_bus_clock bus_clock{stm32_bus_clock::apb1};
};

struct stm32_rcc_descriptor
{
    std::uintptr_t base{0U};
    std::uint16_t gpio_enr_offset{0U};
    std::uint16_t gpio_rstr_offset{0U};
    std::uint8_t gpio_port_count{0U};
    const stm32_clock_entry* entries{nullptr};
    std::size_t entry_count{0U};
};

extern const stm32_rcc_descriptor k_stm32f207_rcc_desc;
extern const stm32_rcc_descriptor k_stm32f407_rcc_desc;
extern const stm32_rcc_descriptor k_stm32f746_rcc_desc;
extern const stm32_rcc_descriptor k_stm32h743_rcc_desc;

/// @brief Portable STM32 RCC clock-gating and reset implementation (RM0033 / RM0090 / RM0433).
class stm32_rcc_clock_gate final : public core::clock_gate
{
public:
    stm32_rcc_clock_gate(const stm32_rcc_descriptor& desc, core::mmio_bus& bus,
                         core::irq_guard_policy& irq_guard, const std::uint32_t* sysclk_hz,
                         const std::uint32_t* apb1_hz, const std::uint32_t* apb2_hz,
                         std::uint32_t clk48_hz = 48000000U) noexcept;

    [[nodiscard]] std::int32_t enable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::int32_t disable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::uint32_t peripheral_clock_hz(std::uint32_t token) const noexcept override;

    [[nodiscard]] std::int32_t reset_peripheral(std::uint32_t token) noexcept;
    [[nodiscard]] std::int32_t reset_register_bit(std::uint32_t rstr_offset,
                                                  std::uint8_t bit_pos) noexcept;

private:
    [[nodiscard]] bool resolve_register(std::uint32_t token, std::uint16_t& enr_offset,
                                        std::uint16_t& rstr_offset, std::uint8_t& bit,
                                        stm32_bus_clock& bus_clock) const noexcept;
    [[nodiscard]] std::int32_t write_enable_bit(std::uint16_t offset, std::uint8_t bit,
                                                bool enable) noexcept;

    const stm32_rcc_descriptor* m_desc{nullptr};
    core::mmio_bus* m_bus{nullptr};
    core::irq_guard_policy* m_irq_guard{nullptr};
    const std::uint32_t* m_sysclk_hz{nullptr};
    const std::uint32_t* m_apb1_hz{nullptr};
    const std::uint32_t* m_apb2_hz{nullptr};
    std::uint32_t m_clk48_hz{48000000U};

    struct bit_hold
    {
        std::uint16_t offset{0xFFFFU};
        std::uint8_t bit{0xFFU};
        std::uint8_t count{0U};
    };

    [[nodiscard]] bit_hold* hold_for(std::uint16_t offset, std::uint8_t bit, bool create) noexcept;

    std::array<bit_hold, 64U> m_holds{};
};

// ── Zynq-7000 SLCR descriptor & clock gate ───────────────────
struct zynq_slcr_descriptor
{
    std::uintptr_t base{0xF8000000U};
    std::uint32_t default_cpu_hz{650000000U};
    std::uint32_t default_uart_ref_hz{100000000U};
};

extern const zynq_slcr_descriptor k_zynq7000_slcr_desc;

/// @brief Portable Zynq-7000 SLCR clock-gating and reset controller (UG585 §25.2 / B.28).
///        Always unlocks SLCR (`0xDF0D`) and re-locks (`0x767B`) within @ref core::irq_lock_guard.
class zynq_slcr_clock_gate final : public core::clock_gate
{
public:
    zynq_slcr_clock_gate(const zynq_slcr_descriptor& desc, core::mmio_bus& bus,
                         core::irq_guard_policy& irq_guard, const std::uint32_t* cpu_clk_hz,
                         std::uint32_t uart_ref_hz = 100000000U) noexcept;

    [[nodiscard]] std::int32_t enable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::int32_t disable_peripheral(std::uint32_t token) noexcept override;
    [[nodiscard]] std::uint32_t peripheral_clock_hz(std::uint32_t token) const noexcept override;

    [[nodiscard]] std::int32_t set_wdt_external_clock(bool external) noexcept;
    [[nodiscard]] std::int32_t configure_spi_ref_clock(std::uint8_t instance,
                                                       std::uint8_t divisor = 8U) noexcept;
    [[nodiscard]] std::int32_t pulse_reset(std::uint32_t rst_ctrl_offset,
                                           std::uint32_t mask) noexcept;

private:
    [[nodiscard]] bool resolve_aper_bit(std::uint32_t token, std::uint8_t& aper_bit,
                                        bool& needs_uart0_ref,
                                        bool& needs_uart1_ref) const noexcept;
    [[nodiscard]] std::uint32_t cpu_1x_hz() const noexcept;

    const zynq_slcr_descriptor* m_desc{nullptr};
    core::mmio_bus* m_bus{nullptr};
    core::irq_guard_policy* m_irq_guard{nullptr};
    const std::uint32_t* m_cpu_clk_hz{nullptr};
    std::uint32_t m_uart_ref_hz{100000000U};
};

} // namespace hephaestus::drivers
