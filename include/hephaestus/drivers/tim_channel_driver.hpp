// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file tim_channel_driver.hpp
/// @brief Channel-level STM32 general-purpose and advanced-control timer driver addressing
///        TIM1..TIM14 by number: time base, PWM, output compare, input capture, break and
///        dead time, and timer input remap (RM0385 §22 TIM1/TIM8, §23 TIM2..TIM5,
///        §24 TIM9..TIM14).
///
/// This driver is independent of @ref stm32_timer_driver (TIM2..TIM7 by @ref hal::timer_id).
/// Do not drive one timer from both drivers. Basic timers TIM6/TIM7 have no channels and are
/// rejected with @ref hal::error::k_no_sys.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── Limits and ownership slot layout ────────────────────────
/// @brief Highest timer number described by @ref stm32_tim_channels_descriptor.
inline constexpr std::uint8_t k_stm32_tim_max_number = 14U;
/// @brief Highest external channel number handled (TIM1/TIM8 CH5/CH6 are internal only and
///        not supported).
inline constexpr std::uint8_t k_stm32_tim_max_channels = 4U;
/// @brief Ownership slots used per timer: slot 0 is the time base, slots 1..4 are channels.
inline constexpr std::size_t k_stm32_tim_lease_slots_per_timer = 5U;
/// @brief Registry capacity needed (relative to the driver's lease base) to cover TIM0..TIM14.
inline constexpr std::size_t k_stm32_tim_lease_slot_count =
    (static_cast<std::size_t>(k_stm32_tim_max_number) + 1U) * k_stm32_tim_lease_slots_per_timer;

/// @brief Ownership slot of the time base of timer @p tim (relative to the lease base).
[[nodiscard]] constexpr std::size_t stm32_tim_timebase_lease_slot(std::uint8_t tim) noexcept
{
    return static_cast<std::size_t>(tim) * k_stm32_tim_lease_slots_per_timer;
}

/// @brief Ownership slot of channel @p channel (1..4) of timer @p tim.
[[nodiscard]] constexpr std::size_t stm32_tim_channel_lease_slot(std::uint8_t tim,
                                                                 std::uint8_t channel) noexcept
{
    return stm32_tim_timebase_lease_slot(tim) + static_cast<std::size_t>(channel);
}

// ── Option register (input remap) values, RM0385 §23.4.22, §23.4.23, §24.5.12 ──
/// @brief TIM2_OR ITR1_RMP[11:10]: source of TIM2 internal trigger 1.
inline constexpr std::uint32_t k_tim2_or_itr1_tim8_trgout = 0U << 10U;
inline constexpr std::uint32_t k_tim2_or_itr1_eth_ptp = 1U << 10U;
inline constexpr std::uint32_t k_tim2_or_itr1_otg_fs_sof = 2U << 10U;
inline constexpr std::uint32_t k_tim2_or_itr1_otg_hs_sof = 3U << 10U;
/// @brief TIM5_OR TI4_RMP[7:6]: source of TIM5 channel 4 input (clock calibration, §5.2.11).
inline constexpr std::uint32_t k_tim5_or_ti4_gpio = 0U << 6U;
inline constexpr std::uint32_t k_tim5_or_ti4_lsi = 1U << 6U;
inline constexpr std::uint32_t k_tim5_or_ti4_lse = 2U << 6U;
/// @note The RTC wakeup interrupt must be enabled for this source to toggle.
inline constexpr std::uint32_t k_tim5_or_ti4_rtc_wakeup = 3U << 6U;
/// @brief TIM11_OR TI1_RMP[1:0]: source of TIM11 channel 1 input.
inline constexpr std::uint32_t k_tim11_or_ti1_gpio = 0U;
inline constexpr std::uint32_t k_tim11_or_ti1_spdifrx_frame_sync = 1U;
/// @brief HSE divided by RCC_CFGR RTCPRE (intended 1 MHz HSE_RTC).
inline constexpr std::uint32_t k_tim11_or_ti1_hse_rtc = 2U;
inline constexpr std::uint32_t k_tim11_or_ti1_mco1 = 3U;

// ── Descriptor ──────────────────────────────────────────────
/// @brief Static capabilities of one STM32 timer instance.
struct stm32_tim_instance_desc
{
    std::uintptr_t base{0U};          ///< 0 means the timer does not exist on this SoC.
    std::uint32_t clock_token{0U};    ///< @ref clock_token_stm32_tim value.
    std::uint16_t update_irq{0U};     ///< NVIC line carrying UIF.
    std::uint16_t cc_irq{0U};         ///< NVIC line carrying CCxIF.
    std::uint8_t counter_bits{16U};   ///< 16 or 32 (TIM2/TIM5).
    std::uint8_t channel_count{0U};   ///< 0 (basic timer), 1, 2 or 4.
    bool advanced{false};             ///< Has RCR, BDTR and complementary outputs CH1N..CH3N.
    bool has_slave_controller{false}; ///< Has SMCR (TRC capture input selectable).
    bool on_apb2{false};              ///< Kernel clock derives from PCLK2 rather than PCLK1.
    std::uint8_t option_offset{0U};   ///< TIMx_OR offset, 0 when the timer has none.
    std::uint32_t option_mask{0U};    ///< Writable bits of TIMx_OR.
};

/// @brief Timer table indexed by timer number (index 0 unused).
struct stm32_tim_channels_descriptor
{
    std::array<stm32_tim_instance_desc, k_stm32_tim_max_number + 1U> timers{};
};

/// @brief STM32F74x/F75x timers (RM0385 Rev 9 Table 1, Table 46 vector table).
extern const stm32_tim_channels_descriptor k_stm32f746_tim_channels_desc;

// ── Configuration types ─────────────────────────────────────
/// @brief OCxM[2:0] output compare modes. OCxM[3] (CCMR bit 16 / 24, the F7 extended
///        retriggerable/combined/asymmetric modes) is always written 0 by this driver.
enum class tim_oc_mode : std::uint8_t
{
    frozen = 0U,
    active_on_match = 1U,
    inactive_on_match = 2U,
    toggle = 3U,
    force_inactive = 4U,
    force_active = 5U,
    pwm_mode1 = 6U,
    pwm_mode2 = 7U
};

enum class tim_pwm_mode : std::uint8_t
{
    mode1 = 0U, ///< Active while CNT < CCR (upcounting).
    mode2 = 1U  ///< Inactive while CNT < CCR (upcounting).
};

enum class tim_polarity : std::uint8_t
{
    active_high = 0U,
    active_low = 1U
};

/// @brief Output compare / PWM channel configuration.
struct tim_output_config
{
    tim_oc_mode mode{tim_oc_mode::frozen};
    tim_polarity polarity{tim_polarity::active_high};
    std::uint32_t compare{0U};
    bool preload{true}; ///< OCxPE: CCR takes effect at the next update event.
    /// Advanced timers, channels 1..3 only; @ref hal::error::k_no_sys otherwise.
    bool complementary_enable{false};
    tim_polarity complementary_polarity{tim_polarity::active_high};
};

/// @brief PWM channel configuration.
struct tim_pwm_config
{
    tim_pwm_mode mode{tim_pwm_mode::mode1};
    tim_polarity polarity{tim_polarity::active_high};
    std::uint32_t compare{0U};
    bool preload{true};
    bool complementary_enable{false};
    tim_polarity complementary_polarity{tim_polarity::active_high};
};

enum class tim_capture_edge : std::uint8_t
{
    rising = 0U,
    falling = 1U,
    both = 2U
};

/// @brief CCxS input selection. For CH1: direct = TI1, indirect = TI2; for CH2 the reverse;
///        likewise CH3/CH4. TRC requires SMCR.TS to select an internal trigger, which this
///        driver leaves to the caller.
enum class tim_capture_input : std::uint8_t
{
    direct = 1U,
    indirect = 2U,
    trc = 3U
};

enum class tim_capture_prescaler : std::uint8_t
{
    div1 = 0U,
    div2 = 1U,
    div4 = 2U,
    div8 = 3U
};

/// @brief Input capture channel configuration.
struct tim_capture_config
{
    tim_capture_edge edge{tim_capture_edge::rising};
    tim_capture_input input{tim_capture_input::direct};
    tim_capture_prescaler prescaler{tim_capture_prescaler::div1};
    std::uint8_t filter{0U}; ///< ICxF, 0..15.
};

/// @brief Break input polarity (BDTR.BKP).
enum class tim_break_polarity : std::uint8_t
{
    active_low = 0U,
    active_high = 1U
};

/// @brief Break and dead-time configuration of an advanced timer (BDTR).
struct tim_break_dead_time_config
{
    std::uint16_t dead_time_ticks{0U}; ///< In tDTS units, 0..1008. Rounded up to the grid.
    bool break_enable{false};
    tim_break_polarity break_polarity{tim_break_polarity::active_low};
    bool automatic_output{false};  ///< AOE: MOE set again at the next update after a break.
    bool main_output_enable{true}; ///< MOE.
};

enum class tim_channel_role : std::uint8_t
{
    unused = 0U,
    output = 1U,
    capture = 2U
};

/// @brief Capture event callback (called from @ref stm32_tim_channel_driver::handle_cc_irq).
using tim_capture_callback = void (*)(std::uint8_t tim, std::uint8_t channel, std::uint32_t value,
                                      void* arg);
/// @brief Update event callback (called from @ref stm32_tim_channel_driver::handle_update_irq).
using tim_update_callback = void (*)(std::uint8_t tim, void* arg);

struct tim_channel_diagnostics
{
    std::uint32_t captures{0U};
    std::uint32_t updates{0U};
    std::uint32_t irq_bus_faults{0U};
    std::uint32_t rollback_failures{0U}; ///< Clock/lease release failures while unwinding.
};

// ── Free helpers ────────────────────────────────────────────
/// @brief Largest dead time representable by BDTR.DTG, in tDTS ticks.
inline constexpr std::uint16_t k_tim_max_dead_time_ticks = 1008U;

/// @brief Encode a dead time in tDTS ticks into BDTR.DTG[7:0] (RM0385 §22.4.20), rounding up
///        to the next representable value so the programmed dead time is never shorter.
///        Ranges: 0..127 step 1, 128..254 step 2, 256..504 step 8, 512..1008 step 16.
/// @param ticks Requested dead time.
/// @param out_dtg Encoded DTG field.
/// @return @ref hal::error::k_ok, or @ref hal::error::k_invalid when @p ticks > 1008.
[[nodiscard]] constexpr std::int32_t tim_encode_dead_time(std::uint16_t ticks,
                                                          std::uint8_t& out_dtg) noexcept
{
    out_dtg = 0U;
    if (ticks <= 127U)
    {
        out_dtg = static_cast<std::uint8_t>(ticks);
        return hal::error::k_ok;
    }
    if (ticks <= 254U)
    {
        const std::uint16_t units = static_cast<std::uint16_t>((ticks + 1U) / 2U);
        out_dtg = static_cast<std::uint8_t>(0x80U | (units - 64U));
        return hal::error::k_ok;
    }
    if (ticks <= 504U)
    {
        const std::uint16_t units = static_cast<std::uint16_t>((ticks + 7U) / 8U);
        out_dtg = static_cast<std::uint8_t>(0xC0U | (units - 32U));
        return hal::error::k_ok;
    }
    if (ticks <= k_tim_max_dead_time_ticks)
    {
        const std::uint16_t units = static_cast<std::uint16_t>((ticks + 15U) / 16U);
        out_dtg = static_cast<std::uint8_t>(0xE0U | (units - 32U));
        return hal::error::k_ok;
    }
    return hal::error::k_invalid;
}

/// @brief Decode BDTR.DTG[7:0] into tDTS ticks (RM0385 §22.4.20).
[[nodiscard]] constexpr std::uint16_t tim_decode_dead_time(std::uint8_t dtg) noexcept
{
    if ((dtg & 0x80U) == 0U)
    {
        return dtg;
    }
    if ((dtg & 0xC0U) == 0x80U)
    {
        return static_cast<std::uint16_t>((64U + (dtg & 0x3FU)) * 2U);
    }
    if ((dtg & 0xE0U) == 0xC0U)
    {
        return static_cast<std::uint16_t>((32U + (dtg & 0x1FU)) * 8U);
    }
    return static_cast<std::uint16_t>((32U + (dtg & 0x1FU)) * 16U);
}

/// @brief Timer kernel clock TIMxCLK from the APB clock tree (RM0385 §5.2, RCC_DCKCFGR1.TIMPRE).
/// @param hclk_hz AHB clock.
/// @param apb_divider APB prescaler division factor (1, 2, 4, 8 or 16).
/// @param timpre RCC_DCKCFGR1.TIMPRE.
/// @return TIMxCLK, or 0 for an invalid divider.
[[nodiscard]] constexpr std::uint32_t
tim_kernel_clock_hz(std::uint32_t hclk_hz, std::uint8_t apb_divider, bool timpre) noexcept
{
    if (apb_divider != 1U && apb_divider != 2U && apb_divider != 4U && apb_divider != 8U &&
        apb_divider != 16U)
    {
        return 0U;
    }
    const std::uint32_t pclk = hclk_hz / apb_divider;
    if (!timpre)
    {
        return (apb_divider == 1U) ? pclk : pclk * 2U;
    }
    return (apb_divider <= 4U) ? hclk_hz : pclk * 4U;
}

// ── Driver ──────────────────────────────────────────────────
/// @brief Channel-level STM32 TIM1..TIM14 driver.
///
/// Ownership: when a registry is supplied, @ref init_timebase acquires the time-base slot
/// (@ref stm32_tim_timebase_lease_slot) and each configure call acquires the channel slot
/// (@ref stm32_tim_channel_lease_slot), both offset by @p lease_base. Use a registry separate
/// from the one given to @ref stm32_timer_driver, whose slots are indexed by hal timer id.
///
/// Status flags: TIMx_SR flags are rc_w0 (writing 0 clears, writing 1 has no effect). The
/// driver clears a flag by writing the complement of its mask and never read-modify-writes SR,
/// so flags that rise between the read and the write are not lost.
class stm32_tim_channel_driver
{
public:
    stm32_tim_channel_driver(const stm32_tim_channels_descriptor& desc, core::environment& env,
                             core::ownership_registry* ownership = nullptr,
                             std::size_t lease_base = 0U,
                             std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    // ── Time base ───────────────────────────────────────────
    /// @brief Enable the clock and program PSC/ARR, latching them with an UG event and
    ///        clearing the resulting UIF. Leaves the counter stopped. Calling again on an
    ///        initialised timer reprograms PSC/ARR (counter stopped first).
    /// @param tim Timer number 1..14.
    /// @param prescaler PSC; the counter clock is timer_clock_hz / (prescaler + 1).
    /// @param auto_reload ARR, 1..0xFFFF on 16-bit timers, 1..0xFFFFFFFF on TIM2/TIM5.
    /// @param timer_clock_hz TIMxCLK; 0 queries the clock gate for the timer token.
    /// @return k_ok, k_invalid (bad timer/ARR/environment), k_no_sys (TIM6/TIM7), k_busy or
    ///         another lease error, a clock gate error, or k_io on bus fault.
    [[nodiscard]] std::int32_t init_timebase(std::uint8_t tim, std::uint16_t prescaler,
                                             std::uint32_t auto_reload,
                                             std::uint32_t timer_clock_hz = 0U) noexcept;
    /// @brief Release every channel, stop the counter, disable interrupts, gate the clock and
    ///        release the time-base lease. When a channel cannot be released the counter and
    ///        clock stay on and that channel's status is returned.
    [[nodiscard]] std::int32_t deinit(std::uint8_t tim) noexcept;
    [[nodiscard]] bool is_initialized(std::uint8_t tim) const noexcept;

    [[nodiscard]] std::int32_t start(std::uint8_t tim) noexcept;
    [[nodiscard]] std::int32_t stop(std::uint8_t tim) noexcept;
    [[nodiscard]] std::int32_t counter(std::uint8_t tim, std::uint32_t& out_count) noexcept;
    /// @return TIMxCLK recorded by @ref init_timebase, 0 when unknown or not initialised.
    [[nodiscard]] std::uint32_t timer_clock_hz(std::uint8_t tim) const noexcept;
    /// @return timer_clock_hz / (PSC + 1), 0 when unknown.
    [[nodiscard]] std::uint32_t counter_clock_hz(std::uint8_t tim) const noexcept;

    // ── Output compare / PWM ────────────────────────────────
    /// @brief Configure @p channel as output compare. Disables the channel output while
    ///        CCMR is changed (CCxS is writable only with CCxE = 0), then enables CCxE (and
    ///        CCxNE when requested).
    [[nodiscard]] std::int32_t configure_output_compare(std::uint8_t tim, std::uint8_t channel,
                                                        const tim_output_config& config) noexcept;
    [[nodiscard]] std::int32_t configure_pwm(std::uint8_t tim, std::uint8_t channel,
                                             const tim_pwm_config& config) noexcept;
    /// @brief Write CCRx of an output channel.
    [[nodiscard]] std::int32_t set_compare(std::uint8_t tim, std::uint8_t channel,
                                           std::uint32_t value) noexcept;
    /// @brief Program BDTR in one write (LOCK = 0, OSSR = OSSI = 0). Advanced timers only.
    [[nodiscard]] std::int32_t
    configure_break_dead_time(std::uint8_t tim, const tim_break_dead_time_config& config) noexcept;
    /// @brief Set or clear BDTR.MOE. Advanced timers only.
    [[nodiscard]] std::int32_t set_main_output(std::uint8_t tim, bool enable) noexcept;

    // ── Input capture ───────────────────────────────────────
    [[nodiscard]] std::int32_t configure_capture(std::uint8_t tim, std::uint8_t channel,
                                                 const tim_capture_config& config) noexcept;
    /// @brief Poll a capture channel.
    /// @return k_ok with @p out_value = CCRx (the read clears CCxIF in hardware); k_no_data when
    ///         CCxIF is clear; k_io when CCxOF was set (overcapture counted, CCxOF cleared,
    ///         @p out_value holds the latest capture); k_invalid for a non-capture channel.
    [[nodiscard]] std::int32_t read_capture(std::uint8_t tim, std::uint8_t channel,
                                            std::uint32_t& out_value) noexcept;
    [[nodiscard]] std::uint32_t overcapture_count(std::uint8_t tim,
                                                  std::uint8_t channel) const noexcept;

    /// @brief Set CCxIE and enable the timer's capture/compare NVIC line.
    [[nodiscard]] std::int32_t enable_capture_interrupt(std::uint8_t tim, std::uint8_t channel,
                                                        tim_capture_callback on_capture, void* arg,
                                                        std::uint8_t priority = 0xA0U) noexcept;
    /// @brief Clear CCxIE; the NVIC line is disabled only when no timer of this driver that
    ///        shares the line still needs it.
    [[nodiscard]] std::int32_t disable_capture_interrupt(std::uint8_t tim,
                                                         std::uint8_t channel) noexcept;
    [[nodiscard]] std::int32_t enable_update_interrupt(std::uint8_t tim,
                                                       tim_update_callback on_update, void* arg,
                                                       std::uint8_t priority = 0xA0U) noexcept;
    [[nodiscard]] std::int32_t disable_update_interrupt(std::uint8_t tim) noexcept;

    /// @brief Release a channel: output disabled, CCMR field and CCxIE cleared, flags cleared,
    ///        lease released.
    [[nodiscard]] std::int32_t release_channel(std::uint8_t tim, std::uint8_t channel) noexcept;
    [[nodiscard]] tim_channel_role channel_role(std::uint8_t tim,
                                                std::uint8_t channel) const noexcept;

    // ── Input remap ─────────────────────────────────────────
    /// @brief Write TIMx_OR (TIM2, TIM5, TIM11 on F74x). Use the k_tim*_or_* constants.
    /// @return k_ok, k_no_sys when the timer has no option register, k_invalid when @p value
    ///         has bits outside the remap field or the timer is not initialised, k_io on fault.
    [[nodiscard]] std::int32_t set_input_remap(std::uint8_t tim, std::uint32_t value) noexcept;

    // ── IRQ dispatch ────────────────────────────────────────
    /// @brief Service CCxIF of capture channels with CCxIE set. Reads CCRx (clearing CCxIF),
    ///        clears only the CCxOF bits it observed, then calls the capture callbacks.
    /// @return true when at least one channel was serviced.
    [[nodiscard]] bool handle_cc_irq(std::uint8_t tim) noexcept;
    /// @brief Service UIF when UIE is set: clears only UIF, then calls the update callback.
    [[nodiscard]] bool handle_update_irq(std::uint8_t tim) noexcept;
    /// @brief @ref handle_update_irq then @ref handle_cc_irq, for single-vector timers.
    [[nodiscard]] bool handle_irq(std::uint8_t tim) noexcept;

    [[nodiscard]] const tim_channel_diagnostics& diagnostics() const noexcept;

private:
    struct channel_state
    {
        tim_capture_callback on_capture{nullptr};
        void* arg{nullptr};
        std::uint32_t overcaptures{0U};
        tim_channel_role role{tim_channel_role::unused};
        bool owns_lease{false};
        bool irq_enabled{false};
    };

    struct timer_state
    {
        std::array<channel_state, k_stm32_tim_max_channels> channels{};
        tim_update_callback on_update{nullptr};
        void* update_arg{nullptr};
        std::uint32_t timer_clock_hz{0U};
        std::uint16_t prescaler{0U};
        bool owns_lease{false};
        bool clock_on{false};
        bool initialized{false};
        bool update_irq_armed{false};
    };

    [[nodiscard]] std::int32_t check_timer(std::uint8_t tim) const noexcept;
    [[nodiscard]] std::int32_t check_ready(std::uint8_t tim) const noexcept;
    [[nodiscard]] std::int32_t check_channel(std::uint8_t tim, std::uint8_t channel) const noexcept;
    [[nodiscard]] std::int32_t acquire_channel(std::uint8_t tim, std::uint8_t channel) noexcept;
    void unwind_channel_lease(std::uint8_t tim, std::uint8_t channel) noexcept;
    void unwind_timebase(std::uint8_t tim) noexcept;
    [[nodiscard]] bool line_in_use(std::uint16_t irq) const noexcept;
    void disarm_line(std::uint16_t irq) noexcept;
    [[nodiscard]] bool cc_irq_needed(const timer_state& state) const noexcept;
    [[nodiscard]] std::uint32_t max_count(std::uint8_t tim) const noexcept;

    const stm32_tim_channels_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_base{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<timer_state, k_stm32_tim_max_number + 1U> m_state{};
    tim_channel_diagnostics m_stats{};
};

} // namespace hephaestus::drivers
