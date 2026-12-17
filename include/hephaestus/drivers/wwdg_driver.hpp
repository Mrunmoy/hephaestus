// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file wwdg_driver.hpp
/// @brief Portable STM32 system window watchdog (WWDG) driver (RM0385 §28).
///
/// Once WDGA is set the WWDG cannot be stopped except by a reset (RM0385 §28.3.2), and EWI
/// cannot be cleared by software (RM0385 §28.5.2). This driver therefore has no stop path:
/// deinit() after start() returns k_perm and leaves the watchdog, its clock and its lease alone.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

struct stm32_wwdg_descriptor
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    std::uint32_t early_wakeup_irq{0U};
    std::uint8_t irq_priority{0x00U};
};

/// @brief STM32F746 WWDG: base 0x40002C00 (RM0385 §2.2.2), IRQ 0 (RM0385 §10.1.2 Table 44).
extern const stm32_wwdg_descriptor k_stm32f746_wwdg_desc;

/// @brief Resolved WWDG register values and the timing they produce.
struct wwdg_config
{
    /// WDGTB[1:0]: counter clock = PCLK1 / 4096 / 2^prescaler_log2, in [0, 3].
    std::uint8_t prescaler_log2{0U};
    /// T[6:0] reload value, in [0x40, 0x7F].
    std::uint8_t counter{0x7FU};
    /// W[6:0] window, in [0x40, 0x7F]. Refresh is allowed only while T[6:0] <= window.
    std::uint8_t window{0x7FU};
    /// Arm EWI in start() (RM0385 §28.4). Needs a callback from set_early_wakeup_callback().
    bool early_wakeup{false};
    /// RM0385 §28.3.4 formula, rounded down to whole microseconds. Because the prescaler phase
    /// is unknown at refresh time the real timeout can be up to one counter tick shorter.
    std::uint32_t timeout_us{0U};
    /// Time after a refresh before the window opens, rounded down (0 = no closed window).
    std::uint32_t window_us{0U};
    /// One counter tick: 4096 x 2^WDGTB PCLK1 cycles, rounded down to whole microseconds.
    std::uint32_t tick_us{0U};
};

/// @brief Early wake-up callback, called from handle_irq() after EWIF is cleared. It runs with
///        the counter at 0x40; refresh() from here is inside any window.
using wwdg_early_wakeup_callback_fn = void (*)(void* arg);

/// @brief Portable STM32 WWDG driver (STM32F2/F4/F7 WWDG IP).
class stm32_wwdg_driver
{
public:
    static constexpr std::uint8_t k_counter_min = 0x40U;
    static constexpr std::uint8_t k_counter_max = 0x7FU;
    static constexpr std::uint8_t k_prescaler_log2_max = 3U;

    stm32_wwdg_driver(const stm32_wwdg_descriptor& desc, core::environment& env,
                      core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
                      std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    /// @brief Solve WDGTB, T[6:0] and W[6:0] for a timeout and a closed-window length.
    ///
    /// tWWDG = tPCLK1 x 4096 x 2^WDGTB x (T[5:0] + 1) (RM0385 §28.3.4). The smallest WDGTB
    /// whose 64-tick range covers @p timeout_us is used, and the tick count is rounded down,
    /// so the resolved timeout never exceeds the request. The closed window is
    /// floor(@p window_us / tick) ticks, so the window opens no later than @p window_us.
    ///
    /// @param pclk1_hz   WWDG kernel clock (APB1 PCLK1).
    /// @param timeout_us Refresh-to-reset time.
    /// @param window_us  Time after a refresh during which a refresh would reset the MCU;
    ///                   0 disables the window (W = 0x7F).
    /// @param out        Resolved configuration (early_wakeup is left false).
    /// @return k_ok, or k_invalid when pclk1_hz is 0, the timeout is shorter than one tick at
    ///         WDGTB = 0 or longer than 64 ticks at WDGTB = 3 (plus less than one tick), or the
    ///         window does not open before the reset.
    [[nodiscard]] static std::int32_t compute_config(std::uint32_t pclk1_hz,
                                                     std::uint32_t timeout_us,
                                                     std::uint32_t window_us,
                                                     wwdg_config& out) noexcept;

    /// @brief Acquire the lease, enable the clock, write CFR, clear EWIF, then set WDGA with T.
    ///
    /// Irreversible on success. If WDGA is already set (hardware watchdog option) the counter is
    /// reloaded first and then the new CFR written; k_again is returned if the current counter is
    /// above the current window, because reloading then would reset the MCU.
    /// @return k_ok, k_invalid (bad config, or early_wakeup without a callback), k_busy (already
    ///         started or lease held), k_again, k_io.
    [[nodiscard]] std::int32_t start(const wwdg_config& config) noexcept;

    /// @brief Reload T[6:0].
    /// @param force Write even when the counter is above the window. That write resets the MCU
    ///              (RM0385 §28.3); use it only to request a watchdog reset deliberately.
    /// @return k_ok, k_invalid (not started), k_again (counter > window, refresh refused), k_io.
    [[nodiscard]] std::int32_t refresh(bool force = false) noexcept;

    /// @brief Read the live T[6:0] counter.
    [[nodiscard]] std::int32_t read_counter(std::uint8_t& out_counter) noexcept;

    /// @brief Register the EWI callback (nullptr clears it).
    [[nodiscard]] std::int32_t
    set_early_wakeup_callback(wwdg_early_wakeup_callback_fn on_early_wakeup, void* arg) noexcept;

    /// @brief Arm EWI on a running watchdog: clear EWIF, set EWI, enable the IRQ line.
    /// @return k_ok, k_invalid (not started or no callback), k_io.
    [[nodiscard]] std::int32_t enable_early_wakeup() noexcept;

    /// @brief Service EWI: clear EWIF (rc_w0) and call the callback.
    /// @return true when EWIF was set.
    [[nodiscard]] bool handle_irq() noexcept;

    /// @brief Release the lease and clock if start() was never called.
    /// @return k_ok, or k_perm once started: the WWDG cannot be stopped and gating its clock
    ///         would freeze the counter, so nothing is changed.
    [[nodiscard]] std::int32_t deinit() noexcept;

    [[nodiscard]] bool is_started() const noexcept;
    [[nodiscard]] const wwdg_config& config() const noexcept;

private:
    [[nodiscard]] bool env_ok() const noexcept;
    [[nodiscard]] std::uint32_t cfr_value(const wwdg_config& config) const noexcept;
    [[nodiscard]] std::int32_t release_resources() noexcept;

    const stm32_wwdg_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_owns_lease{false};
    bool m_clock_enabled{false};
    bool m_started{false};
    wwdg_config m_config{};
    wwdg_early_wakeup_callback_fn m_on_early_wakeup{nullptr};
    void* m_early_wakeup_arg{nullptr};
};

static_assert(std::is_trivially_destructible_v<stm32_wwdg_driver>);

} // namespace hephaestus::drivers
