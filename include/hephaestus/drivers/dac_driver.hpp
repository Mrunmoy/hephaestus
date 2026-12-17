// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file dac_driver.hpp
/// @brief Portable dual-channel STM32 12-bit DAC driver (RM0385 §16) with the ES0290 §2.6
///        DMA underrun and DMA stop workarounds.
///
/// Pin muxing is the caller's job. On STM32F746, PA4 is DAC_OUT1 and PA5 is DAC_OUT2; RM0385
/// §16.2 note asks for both pins in analog mode before the channel is enabled.
///
/// Timing (DS10916 Rev 5 Table 74, STM32F746):
/// - tWAKEUP after setting ENx: 6.5 us typical, 10 us max (CLOAD <= 50 pF, RLOAD >= 5 kOhm).
///   init_channel() waits @ref stm32_dac_descriptor::wakeup_us after enabling the channel.
/// - tSETTLING, buffer ON (full-scale code step to +/-4 LSB): 3 us typical, 6 us max with
///   CLOAD <= 50 pF and RLOAD >= 5 kOhm.
/// - Buffer OFF: the datasheet gives no settling time. The output impedance is up to 15 kOhm and
///   a load of at least 1.5 MOhm is needed for 1% accuracy, so settling is set by the external
///   RC and must be characterised on the board.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

/// @brief DS10916 Table 74 tWAKEUP maximum, in microseconds.
inline constexpr std::uint32_t k_stm32f746_dac_wakeup_max_us = 10U;
/// @brief DS10916 Table 74 tSETTLING maximum with the output buffer on, in microseconds.
inline constexpr std::uint32_t k_stm32f746_dac_settling_buffered_max_us = 6U;

struct stm32_dac_descriptor
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    /// NVIC line carrying DMAUDR1/DMAUDR2 (TIM6_DAC on F7).
    std::uint32_t underrun_irq{0U};
    std::uint8_t irq_priority{0x80U};
    /// True when the NVIC line is shared with another peripheral (TIM6 on F7). The driver then
    /// enables the line but never disables it.
    bool irq_line_shared{true};
    /// Delay applied after ENx is set (tWAKEUP).
    std::uint32_t wakeup_us{k_stm32f746_dac_wakeup_max_us};
    /// Bound on the SWTRIGx self-clear poll.
    std::uint64_t timeout_us{1000U};
    std::uint32_t max_polls{10000U};
};

/// @brief STM32F746 DAC: base 0x40007400 (RM0385 §2.2.2), TIM6_DAC IRQ 54 (RM0385 §10.1.2 Table
/// 44).
extern const stm32_dac_descriptor k_stm32f746_dac_desc;

enum class dac_channel : std::uint8_t
{
    channel1 = 0U,
    channel2 = 1U
};

/// @brief Conversion trigger (TENx + TSELx, RM0385 §16.3.6 Table 103).
enum class dac_trigger : std::uint8_t
{
    none,     ///< TENx = 0: DHR is copied to DOR one APB1 cycle after each write.
    software, ///< TSEL = 111, conversion on software_trigger().
    tim6_trgo,
    tim8_trgo,
    tim7_trgo,
    tim5_trgo,
    tim2_trgo,
    tim4_trgo,
    exti9
};

/// @brief Wave generator (WAVEx, RM0385 §16.3.8-16.3.9). Requires a trigger other than none.
enum class dac_wave : std::uint8_t
{
    none,
    noise,
    triangle
};

/// @brief Data holding register format (RM0385 §16.3.3).
enum class dac_alignment : std::uint8_t
{
    right12, ///< value in [0, 0x0FFF]
    left12,  ///< value in [0, 0xFFF0] with bits 3:0 zero
    right8   ///< value in [0, 0x00FF]
};

struct dac_channel_config
{
    bool output_buffer{true};
    dac_trigger trigger{dac_trigger::none};
    dac_wave wave{dac_wave::none};
    /// MAMPx: LFSR mask / triangle amplitude 2^(n+1)-1, n in [0, 11]. Must be 0 without a wave.
    std::uint8_t amplitude{0U};
};

/// @brief Underrun callback, invoked from handle_irq() after DMAUDRx is cleared.
/// ES0290 §2.6.1: DMAUDR does not stop the DMA stream. The callback (or code it signals) must
/// clear EN in the DMA stream's DMA_SxCR and then call disable_dma().
using dac_underrun_callback_fn = void (*)(void* arg, dac_channel channel);

/// @brief Portable STM32 DAC driver (STM32F2/F4/F7 DAC IP, RM0385 §16).
///
/// One instance drives both channels of one DAC. Each channel takes its own ownership lease:
/// channel1 uses @p lease_slot and channel2 uses @p lease_slot + 1. The peripheral clock is
/// enabled when the first channel is initialised and released when no channel is held.
class stm32_dac_driver
{
public:
    static constexpr std::size_t k_channel_count = 2U;

    stm32_dac_driver(const stm32_dac_descriptor& desc, core::environment& env,
                     core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                     std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    // ── Channel lifecycle ────────────────────────────────────

    /// @brief Configure and enable one channel (BOFFx, TENx, TSELx, WAVEx, MAMPx, then ENx).
    /// @return k_ok, k_invalid (bad config or environment), k_busy (channel already configured
    ///         or lease held by another owner), k_again (ES0290 §2.6.2: a DMA stop on this
    ///         channel still needs the DAC clock cycled; release both channels first), k_io.
    [[nodiscard]] std::int32_t init_channel(dac_channel channel,
                                            const dac_channel_config& config) noexcept;

    /// @brief Disable one channel, stop its DMA (ES0290 §2.6.2 sequence), release its lease, and
    ///        release the clock when no channel remains.
    [[nodiscard]] std::int32_t deinit_channel(dac_channel channel) noexcept;

    [[nodiscard]] bool is_channel_ready(dac_channel channel) const noexcept;

    // ── Data path ────────────────────────────────────────────

    /// @brief Write one channel's data holding register.
    /// @return k_ok, k_invalid (channel not configured or value out of range for @p alignment),
    ///         k_io.
    [[nodiscard]] std::int32_t write(dac_channel channel, std::uint16_t value,
                                     dac_alignment alignment) noexcept;

    /// @brief Write both channels with one dual-register access (DHR12RD / DHR12LD / DHR8RD).
    ///        Both channels must be configured by this instance.
    [[nodiscard]] std::int32_t write_dual(std::uint16_t value1, std::uint16_t value2,
                                          dac_alignment alignment) noexcept;

    /// @brief Set SWTRIGx and wait (bounded) for the hardware to clear it.
    /// @return k_ok, k_invalid (channel trigger is not software), k_timed_out, k_io.
    [[nodiscard]] std::int32_t software_trigger(dac_channel channel) noexcept;

    /// @brief Read DORx (the value currently converted).
    [[nodiscard]] std::int32_t read_output(dac_channel channel, std::uint16_t& out_value) noexcept;

    // ── DMA ──────────────────────────────────────────────────

    /// @brief Clear a stale DMAUDRx, then set DMAENx and DMAUDRIEx and arm the underrun IRQ.
    ///        The DMA stream itself is configured by the caller.
    /// @return k_ok, k_invalid (channel not configured or trigger is none/software: RM0385
    ///         §16.3.7 issues DMA requests only on hardware triggers), k_io.
    [[nodiscard]] std::int32_t enable_dma(dac_channel channel) noexcept;

    /// @brief Stop DMA on one channel with the ES0290 §2.6.2 sequence.
    ///
    /// The caller clears EN of the DMA stream first (ES0290 §2.6.1). This call then:
    /// 1. reads DAC_SR and, if DMAUDRx is set, clears it, counts it and sets @p out_underrun;
    /// 2. clears DMAENx and DMAUDRIEx;
    /// 3. clears ENx, so the channel must be configured again with init_channel();
    /// 4. cycles the DAC clock if the other channel is not configured. When the other channel is
    ///    still running the clock cannot be gated without stopping it, so init_channel() on this
    ///    channel returns k_again until both channels have been released.
    /// A clock gate error in step 4 is returned. If gating failed, the clock stays on and the
    /// restart stays pending. If re-enabling failed, the clock stays gated and init_channel()
    /// enables it again before touching the DAC.
    [[nodiscard]] std::int32_t disable_dma(dac_channel channel, bool& out_underrun) noexcept;

    [[nodiscard]] bool is_dma_enabled(dac_channel channel) const noexcept;
    [[nodiscard]] std::uint32_t underrun_count(dac_channel channel) const noexcept;

    // ── Interrupts ───────────────────────────────────────────

    /// @brief Register the underrun callback (nullptr clears it).
    [[nodiscard]] std::int32_t set_underrun_callback(dac_underrun_callback_fn on_underrun,
                                                     void* arg) noexcept;

    /// @brief Service DMAUDRx for the channels this instance holds: clear the flag (w1),
    ///        count it, and invoke the callback.
    /// @return true when at least one underrun was handled.
    [[nodiscard]] bool handle_irq() noexcept;

private:
    struct channel_state
    {
        dac_channel_config config{};
        bool owns_lease{false};
        bool configured{false};
        bool dma_enabled{false};
        bool restart_pending{false};
        std::uint32_t underruns{0U};
    };

    [[nodiscard]] bool env_ok() const noexcept;
    [[nodiscard]] std::int32_t acquire_lease(std::size_t index) noexcept;
    [[nodiscard]] std::int32_t release_lease(std::size_t index) noexcept;
    [[nodiscard]] std::int32_t ensure_clock() noexcept;
    [[nodiscard]] std::int32_t release_clock_if_idle() noexcept;
    [[nodiscard]] bool check_and_clear_underrun(std::size_t index) noexcept;
    [[nodiscard]] std::int32_t stop_dma(std::size_t index, bool& out_underrun) noexcept;
    void modify_cr(std::uint32_t clear_mask, std::uint32_t set_mask) noexcept;

    const stm32_dac_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_clock_enabled{false};
    std::array<channel_state, k_channel_count> m_channels{};
    dac_underrun_callback_fn m_on_underrun{nullptr};
    void* m_underrun_arg{nullptr};
};

static_assert(std::is_trivially_destructible_v<stm32_dac_driver>);

} // namespace hephaestus::drivers
