// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file adc_driver.hpp
/// @brief Dependency-injected STM32F2/F4 ADC v2 and Zynq-7000 PS XADCIF drivers.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Descriptor for STM32F2/F4 12-bit SAR ADC family (RM0033 §10, RM0090 §13).
struct stm32_adc_v2_desc
{
    std::array<std::uintptr_t, 3U> bases;
    std::uintptr_t common_base;
    std::uint8_t max_channel;
};

inline constexpr stm32_adc_v2_desc k_stm32f207_adc_desc{
    {0x40012000U, 0x40012100U, 0x40012200U},
    0x40012300U,
    18U,
};

inline constexpr stm32_adc_v2_desc k_stm32f407_adc_desc{
    {0x40012000U, 0x40012100U, 0x40012200U},
    0x40012300U,
    18U,
};

/// @brief Portable STM32F2/F4 ADC driver supporting single-shot polled and timer-triggered DMA.
class stm32_adc_v2 final
{
public:
    constexpr stm32_adc_v2(const stm32_adc_v2_desc& desc, core::environment& env) noexcept
        : m_desc(desc)
        , m_env(env)
    {
    }

    [[nodiscard]] std::int32_t init(const hal::adc_config& config) noexcept;
    [[nodiscard]] std::int32_t dma_init(const hal::adc_dma_config& config) noexcept;
    [[nodiscard]] std::int32_t dma_start(hal::adc_id id) noexcept;
    [[nodiscard]] std::int32_t dma_stop(hal::adc_id id) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::adc_id id) noexcept;
    [[nodiscard]] std::uint32_t data_register(hal::adc_id id) const noexcept;
    [[nodiscard]] std::int32_t read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                    std::uint32_t timeout_loops) noexcept;

private:
    [[nodiscard]] bool valid_id(hal::adc_id id) const noexcept;
    void enable_clock(hal::adc_id id) noexcept;
    void set_sample_time(std::uintptr_t base, std::uint8_t channel,
                         hal::adc_sample_time sample_time) noexcept;

    stm32_adc_v2_desc m_desc;
    core::environment& m_env;
    std::array<hal::adc_sample_time, 3U> m_sample_times{
        hal::adc_sample_time::cycles84,
        hal::adc_sample_time::cycles84,
        hal::adc_sample_time::cycles84,
    };
    std::array<bool, 3U> m_clock_enabled{false, false, false};
};

/// @brief Optional board hook for releasing PL PROG_B / checking PCFG_INIT (UG585 Table 6-20/6-22).
class zynq_xadc_board_hooks
{
public:
    [[nodiscard]] virtual bool ensure_pl_ready(core::mmio_bus& bus,
                                               core::monotonic_clock& clock) noexcept = 0;

protected:
    ~zynq_xadc_board_hooks() noexcept = default;
};

/// @brief Descriptor for Zynq-7000 PS XADCIF (UG585 Ch. 30).
struct zynq_xadc_desc
{
    std::uintptr_t xadc_if_base;
    std::uint32_t init_timeout_loops;
    std::uint32_t settle_us;
};

inline constexpr zynq_xadc_desc k_zynq7000_xadc_desc{
    0xF8007100U,
    100000U,
    2000U,
};

/// @brief Portable Zynq-7000 PS XADCIF DRP driver.
class zynq_xadc final
{
public:
    constexpr zynq_xadc(const zynq_xadc_desc& desc, core::environment& env,
                        zynq_xadc_board_hooks* hooks = nullptr) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
    {
    }

    [[nodiscard]] std::int32_t init(const hal::adc_config& config) noexcept;
    void deinit() noexcept;
    [[nodiscard]] bool is_ready() const noexcept;
    [[nodiscard]] std::int32_t read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                    std::uint32_t timeout_loops) noexcept;

private:
    [[nodiscard]] bool wait_cmd_fifo_empty(std::uint32_t timeout_loops) noexcept;
    void drain_rd_fifo() noexcept;

    zynq_xadc_desc m_desc;
    core::environment& m_env;
    zynq_xadc_board_hooks* m_hooks;
    bool m_ready{false};
};

// ── STM32H7 ADC (RM0433 §25) ─────────────────────────────────
struct stm32_adc_h7_desc
{
    std::array<std::uintptr_t, 3U> bases{};
    std::array<std::uintptr_t, 3U> common_bases{};
    std::uint8_t max_channel{19U};
};

extern const stm32_adc_h7_desc k_stm32h743_adc_desc;

/// @brief STM32H743 ADC1..ADC3 single-ended polled conversions (RM0433 §25.4, §25.6).
class stm32_adc_h7
{
public:
    static constexpr std::uint32_t k_default_max_polls = 200000U;

    stm32_adc_h7(const stm32_adc_h7_desc& desc, core::environment& env,
                 core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::adc_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::adc_id id) noexcept;
    [[nodiscard]] std::int32_t read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                    std::uint32_t timeout_loops) noexcept;
    [[nodiscard]] std::int32_t dma_init(const hal::adc_dma_config& config) noexcept;
    [[nodiscard]] std::int32_t dma_start(hal::adc_id id) noexcept;
    [[nodiscard]] std::int32_t dma_stop(hal::adc_id id) noexcept;

private:
    struct instance_state
    {
        bool ready{false};
        hal::adc_sample_time sample_time{hal::adc_sample_time::cycles84};
    };

    [[nodiscard]] static bool valid_id(hal::adc_id id) noexcept;
    [[nodiscard]] static std::size_t index_of(hal::adc_id id) noexcept;

    const stm32_adc_h7_desc* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<instance_state, 3U> m_state{};
};

} // namespace hephaestus::drivers
