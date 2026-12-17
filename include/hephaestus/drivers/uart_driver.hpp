// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file uart_driver.hpp
/// @brief Portable STM32 USART v1/v2 and Zynq-7000 Cadence UART driver classes.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/core/ring_buffer.hpp"
#include "hephaestus/drivers/detail/cadence_uart_core.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/uart.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 USART v1 (F207/F407) & v2 (H743) ───────────────────
enum class stm32_uart_ip : std::uint8_t
{
    v1_f2_f4 = 0U,
    v2_h7 = 1U
};

struct stm32_uart_instance_desc
{
    std::uintptr_t base{0U};
    std::uint8_t irqn{0U};
    bool on_apb2{false};
};

struct stm32_uart_descriptor
{
    stm32_uart_ip ip_version{stm32_uart_ip::v1_f2_f4};
    std::array<stm32_uart_instance_desc, 6U> ports{};
};

extern const stm32_uart_descriptor k_stm32f207_uart_desc;
extern const stm32_uart_descriptor k_stm32f407_uart_desc;
extern const stm32_uart_descriptor k_stm32f746_uart_desc;
extern const stm32_uart_descriptor k_stm32h743_uart_desc;

/// @brief RS-485 driver-enable timing for the v2 (F7/H7) USART IP, RM0385 §34.5.20.
/// The DE output appears on the USARTx_RTS/DE pin; muxing it is the caller's job.
struct stm32_uart_rs485_config
{
    /// DEAT: delay from DE assertion to the start bit, in sample-time units (1/16 bit with
    /// OVER8 = 0). 0..31.
    std::uint8_t assertion_time{0U};
    /// DEDT: delay from the end of the last stop bit to DE de-assertion, same units. 0..31.
    std::uint8_t deassertion_time{0U};
    /// DEP: DE is active low (transceiver with an inverted enable).
    bool active_low{false};
};

/// @brief Portable STM32 USART driver supporting USART1..USART6 (rejects invalid uart0).
class stm32_uart
{
public:
    static constexpr std::uint32_t k_default_max_polls = 1000000U;

    stm32_uart(const stm32_uart_descriptor& desc, core::environment& env,
               core::ownership_registry* ownership = nullptr,
               std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::uart_config& config,
                                    std::uint32_t periph_clk_hz = 0U) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::uart_id id) noexcept;

    // ── RS-485 ────────────────────────────────────────────────
    /// @brief Enable hardware driver-enable (CR3.DEM) with the given polarity and timing. The
    ///        USART is disabled while DEM/DEP/DEAT/DEDT are written and then re-enabled. Before
    ///        clearing UE it waits up to @p timeout_us for ISR.TC, so a frame still shifting out
    ///        is not cut (RM0385 §34.5.2). Re-enabling with TE set makes the USART send one idle
    ///        frame before the next data byte.
    /// @return k_ok; k_invalid when the port is not initialised or a time exceeds 31;
    ///         k_no_sys on the v1 (F2/F4) IP, which has no DE output; k_timed_out when TC never
    ///         set (nothing changed); k_io on a bus fault.
    [[nodiscard]] std::int32_t
    configure_rs485(hal::uart_id id, const stm32_uart_rs485_config& config,
                    std::uint64_t timeout_us = 100000U,
                    std::uint32_t max_polls = k_default_max_polls) noexcept;
    /// @brief Clear DEM/DEP/DEAT/DEDT (UE cycled as above, after the same TC wait).
    /// @return k_ok, k_invalid when not initialised, k_no_sys on the v1 IP, k_timed_out, k_io.
    [[nodiscard]] std::int32_t
    disable_rs485(hal::uart_id id, std::uint64_t timeout_us = 100000U,
                  std::uint32_t max_polls = k_default_max_polls) noexcept;

    /// @brief Polled transmit. Interrupts are masked only to recheck TXE and store each
    ///        character, never while waiting for the transmitter, so an IRQ deadline shorter
    ///        than a line still holds. Output from an IRQ that prints during write() can
    ///        therefore land between two characters of the string.
    /// @return k_ok; k_invalid for a bad port or null data; k_timed_out when TXE never set
    ///         within timeout_us or max_polls; k_io on a bus fault.
    [[nodiscard]] std::int32_t put_char(hal::uart_id id, char c, std::uint64_t timeout_us = 100000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::int32_t write(hal::uart_id id, const char* data, std::size_t length,
                                     std::uint64_t timeout_us = 100000U,
                                     std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::int32_t write_string(hal::uart_id id, const char* str,
                                            std::uint64_t timeout_us = 100000U,
                                            std::uint32_t max_polls = k_default_max_polls) noexcept;

    [[nodiscard]] std::int32_t get_char(hal::uart_id id, char& out,
                                        std::uint64_t timeout_us = 1000000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] bool try_get_char(hal::uart_id id, char* out) noexcept;

    [[nodiscard]] std::int32_t
    rx_interrupt_enable(hal::uart_id id, hal::uart_rx_notify_fn notify_fn, void* arg) noexcept;
    [[nodiscard]] std::int32_t rx_interrupt_disable(hal::uart_id id) noexcept;

    [[nodiscard]] std::uint8_t rx_buffer_count(hal::uart_id id) const noexcept;
    [[nodiscard]] std::uint32_t rx_dropped_count(hal::uart_id id) const noexcept;
    [[nodiscard]] std::uint32_t rx_overrun_count(hal::uart_id id) const noexcept;

    void handle_rx_irq(hal::uart_id id) noexcept;

private:
    struct port_state
    {
        core::spsc_ring_buffer<std::uint8_t, 64U> rx_ring{};
        hal::uart_rx_notify_fn notify_fn{nullptr};
        void* notify_arg{nullptr};
        std::uint32_t overrun_count{0U};
        bool irq_enabled{false};
        bool initialized{false};
    };

    [[nodiscard]] static std::int32_t port_index(hal::uart_id id) noexcept;
    [[nodiscard]] std::int32_t put_char_short_lock(std::uint8_t idx, char c,
                                                   std::uint64_t timeout_us,
                                                   std::uint32_t max_polls) noexcept;
    [[nodiscard]] std::int32_t wait_tx_complete_v2(std::uintptr_t base, std::uint64_t timeout_us,
                                                   std::uint32_t max_polls) noexcept;

    const stm32_uart_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<port_state, 6U> m_ports{};
};

// ── Zynq-7000 Cadence UART ───────────────────────────────────
struct cadence_uart_instance_desc
{
    std::uintptr_t base{0U};
    std::uint32_t gic_id{0U};
};

struct cadence_uart_descriptor
{
    std::array<cadence_uart_instance_desc, 2U> ports{};
};

extern const cadence_uart_descriptor k_zynq7000_uart_desc;

/// @brief Portable Zynq-7000 Cadence UART driver (UART0 / UART1).
class cadence_uart
{
public:
    static constexpr std::uint32_t k_default_max_polls = detail::k_cadence_default_max_polls;

    cadence_uart(const cadence_uart_descriptor& desc, core::environment& env,
                 core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::uart_config& config,
                                    std::uint32_t ref_clk_hz = 0U) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::uart_id id) noexcept;

    [[nodiscard]] std::int32_t put_char(hal::uart_id id, char c, bool caller_irqs_masked = false,
                                        std::uint64_t timeout_us = 100000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::int32_t write(hal::uart_id id, const char* data, std::size_t length,
                                     bool caller_irqs_masked = false,
                                     std::uint64_t timeout_us = 100000U,
                                     std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::int32_t write_string(hal::uart_id id, const char* str,
                                            bool caller_irqs_masked = false,
                                            std::uint64_t timeout_us = 100000U,
                                            std::uint32_t max_polls = k_default_max_polls) noexcept;

    [[nodiscard]] std::int32_t get_char(hal::uart_id id, char& out,
                                        std::uint64_t timeout_us = 1000000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] bool try_get_char(hal::uart_id id, char* out) noexcept;

    [[nodiscard]] std::int32_t
    rx_interrupt_enable(hal::uart_id id, hal::uart_rx_notify_fn notify_fn, void* arg) noexcept;
    [[nodiscard]] std::int32_t rx_interrupt_disable(hal::uart_id id) noexcept;

    [[nodiscard]] std::uint8_t rx_buffer_count(hal::uart_id id) const noexcept;
    [[nodiscard]] std::uint32_t rx_dropped_count(hal::uart_id id) const noexcept;
    [[nodiscard]] std::uint32_t tx_dropped_count(hal::uart_id id) const noexcept;
    [[nodiscard]] std::uint32_t rx_overrun_count(hal::uart_id id) const noexcept;

    [[nodiscard]] bool handle_irq_by_gic_id(std::uint32_t gic_id) noexcept;

    [[nodiscard]] static std::uint8_t instance_index(hal::uart_id id) noexcept;

private:
    const cadence_uart_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<detail::cadence_uart_state, 2U> m_ports{};
};

} // namespace hephaestus::drivers
