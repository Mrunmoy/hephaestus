// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file exti_driver.hpp
/// @brief Portable STM32 EXTI line controller with SYSCFG GPIO routing (RM0385 §7, §11).
/// @note Covers the 24-line EXTI with IMR/EMR/RTSR/FTSR/SWIER/PR at offsets 0x00..0x14 and
///       SYSCFG_EXTICR1..4 4-bit port selectors. The STM32H7 EXTI is a different IP and is not
///       served by this driver.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

/// @brief Upper bound on EXTI lines any descriptor may declare (one PR bit per line).
inline constexpr std::size_t k_exti_max_lines = 32U;
/// @brief Number of EXTI lines routable from GPIO pins through SYSCFG_EXTICRx.
inline constexpr std::uint8_t k_exti_gpio_lines = 16U;
/// @brief Marks a line whose interrupt has no NVIC vector reachable through EXTI.
inline constexpr std::uint32_t k_exti_no_irq = 0xFFFFFFFFU;

/// @brief Edge selection programmed into EXTI_RTSR / EXTI_FTSR.
enum class exti_edge : std::uint8_t
{
    rising = 1U,
    falling = 2U,
    both = 3U
};

/// @brief Whether a line raises an NVIC interrupt (IMR) or a wake-up event pulse (EMR).
enum class exti_mode : std::uint8_t
{
    interrupt = 0U,
    event = 1U
};

/// @brief Edge callback invoked from @ref stm32_exti_driver::handle_irq_group.
/// @param arg Caller context given at registration.
/// @param line EXTI line that fired.
using exti_edge_callback = void (*)(void* arg, std::uint8_t line) noexcept;

/// @brief Register layout, routing, and NVIC wiring of one EXTI + SYSCFG instance.
struct stm32_exti_descriptor
{
    std::uintptr_t exti_base{0U};
    std::uintptr_t syscfg_base{0U};
    std::array<std::uint32_t, 4> exticr_offsets{};
    std::uint32_t syscfg_clock_token{0U};
    /// Lines implemented by the EXTI (bits above this in IMR/PR are reserved).
    std::uint8_t line_count{0U};
    /// GPIO ports encodable in an EXTICR field (A = 0 ... last = port_count - 1).
    std::uint8_t port_count{0U};
    std::uint8_t irq_priority{0x80U};
    /// NVIC IRQ number per line; lines sharing a number form one IRQ group.
    std::array<std::uint32_t, k_exti_max_lines> line_irq{};
};

/// @brief STM32F74x/75x EXTI (0x40013C00) and SYSCFG (0x40013800), RM0385 §2.2.2.
extern const stm32_exti_descriptor k_stm32f746_exti_desc;

/// @brief Dispatcher counters.
struct exti_diagnostics
{
    /// Group IRQs entered with no pending, unmasked, registered line.
    std::uint32_t spurious_irqs{0U};
    /// Callbacks invoked.
    std::uint32_t dispatched_edges{0U};
    /// Pending, unmasked lines in a dispatched group that this driver does not own (left set).
    std::uint32_t unowned_pending{0U};
};

/// @brief Portable STM32 EXTI driver with per-line ownership and grouped IRQ dispatch.
/// @note One instance is expected per EXTI. When several software components share the EXTI,
///       pass an @ref core::ownership_registry with one slot per line starting at
///       @p lease_slot_base; each line is then leased to @p owner_id while configured.
class stm32_exti_driver
{
public:
    stm32_exti_driver(const stm32_exti_descriptor& desc, core::environment& env,
                      core::ownership_registry* ownership = nullptr,
                      std::size_t lease_slot_base = 0U,
                      std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    // ── lifecycle ────────────────────────────────────────────
    /// @brief Enable the SYSCFG clock (needed for EXTICR writes).
    /// @return k_ok, k_invalid on an incomplete environment, or the clock gate error.
    [[nodiscard]] std::int32_t init() noexcept;
    /// @brief Disable every line this driver configured and release the SYSCFG clock.
    /// @return k_ok or the first error met; every line is still attempted.
    [[nodiscard]] std::int32_t deinit() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept;

    // ── line configuration ───────────────────────────────────
    /// @brief Route GPIO @p port / @p pin to EXTI line @p pin and arm it as an interrupt.
    /// @param port GPIO port written into SYSCFG_EXTICRx.
    /// @param pin Pin number 0..15; it is also the EXTI line number.
    /// @param edge Trigger edge(s).
    /// @param on_edge Callback run by the dispatcher (must not be null).
    /// @param arg Context passed to @p on_edge.
    /// @return k_ok, k_invalid on bad arguments or before init, k_busy when the line is routed
    ///         to another port or leased to another owner, k_io on a bus fault.
    [[nodiscard]] std::int32_t configure_gpio_line(hal::gpio_port port, std::uint8_t pin,
                                                   exti_edge edge, exti_edge_callback on_edge,
                                                   void* arg) noexcept;

    /// @brief Arm an internal line (16..line_count-1: PVD, RTC, USB/ETH wake-up, LPTIM1).
    /// @param line EXTI line number.
    /// @param edge Trigger edge(s).
    /// @param mode Interrupt (IMR + NVIC) or event (EMR only).
    /// @param on_edge Callback; required for interrupt mode, must be null for event mode.
    /// @param arg Context passed to @p on_edge.
    /// @return k_ok, k_invalid, k_busy when leased to another owner, k_no_sys when interrupt
    ///         mode is requested on a line with no EXTI-routed NVIC vector, k_io on a bus fault.
    [[nodiscard]] std::int32_t configure_internal_line(std::uint8_t line, exti_edge edge,
                                                       exti_mode mode, exti_edge_callback on_edge,
                                                       void* arg) noexcept;

    /// @brief Mask the line, clear its edges and pending bit, and release its lease.
    /// @note The NVIC group IRQ is disabled only when no other line of the group stays armed.
    /// @return k_ok, k_invalid, k_no_entry if this driver does not hold the line, k_io.
    [[nodiscard]] std::int32_t disable_line(std::uint8_t line) noexcept;

    // ── pending state ────────────────────────────────────────
    /// @brief Set EXTI_SWIER for a line this driver holds.
    /// @return k_ok, k_invalid, k_perm if the line is not held by this driver, k_io.
    [[nodiscard]] std::int32_t software_trigger(std::uint8_t line) noexcept;
    /// @brief Read the line's EXTI_PR bit.
    /// @return k_ok, k_invalid, or k_io; @p out_pending is false on error.
    [[nodiscard]] std::int32_t pending(std::uint8_t line, bool& out_pending) noexcept;
    /// @brief Clear the line's EXTI_PR bit (write-1-to-clear, only if it is pending).
    /// @return k_ok, k_invalid, k_perm if the line is not held by this driver, k_io.
    [[nodiscard]] std::int32_t clear_pending(std::uint8_t line) noexcept;

    // ── IRQ dispatch ─────────────────────────────────────────
    /// @brief Dispatch a single-line vector (EXTI0..EXTI4, PVD, RTC_Alarm, ...).
    /// @return See @ref handle_irq_group.
    [[nodiscard]] std::int32_t handle_irq_line(std::uint8_t line) noexcept;
    /// @brief Dispatch a group vector such as EXTI9_5 (5, 9) or EXTI15_10 (10, 15).
    /// @note Clears in EXTI_PR exactly the pending, unmasked lines this driver holds, then
    ///       calls each line's on_edge outside the critical section.
    /// @return k_ok if at least one line was handled, k_no_data for a spurious entry,
    ///         k_invalid on a bad range, k_io on a bus fault.
    [[nodiscard]] std::int32_t handle_irq_group(std::uint8_t first_line,
                                                std::uint8_t last_line) noexcept;

    [[nodiscard]] const exti_diagnostics& diagnostics() const noexcept;

private:
    struct line_state
    {
        exti_edge_callback on_edge{nullptr};
        void* arg{nullptr};
        std::uint8_t port{0U};
        exti_mode mode{exti_mode::interrupt};
        bool active{false};
        bool leased{false};
    };

    [[nodiscard]] bool environment_ready() const noexcept;
    [[nodiscard]] bool line_valid(std::uint8_t line) const noexcept;
    [[nodiscard]] std::int32_t arm_line(std::uint8_t line, exti_edge edge, exti_mode mode,
                                        exti_edge_callback on_edge, void* arg, bool route_gpio,
                                        std::uint8_t port) noexcept;
    [[nodiscard]] std::int32_t acquire_line(std::uint8_t line) noexcept;
    [[nodiscard]] std::int32_t release_line(std::uint8_t line) noexcept;
    [[nodiscard]] bool irq_group_armed(std::uint32_t irq, std::uint8_t except_line) const noexcept;
    void clear_pending_if_set(std::uint32_t mask) noexcept;

    const stm32_exti_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::size_t m_lease_slot_base{0U};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    bool m_initialized{false};
    std::uint32_t m_interrupt_mask{0U};
    std::array<line_state, k_exti_max_lines> m_lines{};
    exti_diagnostics m_stats{};
};

static_assert(std::is_trivially_destructible_v<stm32_exti_driver>,
              "EXTI driver must be trivially destructible");

} // namespace hephaestus::drivers
