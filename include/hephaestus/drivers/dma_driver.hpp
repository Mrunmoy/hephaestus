// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file dma_driver.hpp
/// @brief Portable STM32 DMA v2 (F207/F407) and Zynq-7000 PL330 DMAC drivers.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 DMA v2 (RM0033 §9 / RM0090 §10 / ST-AN4031) ────────
struct stm32_dma_v2_descriptor
{
    std::uintptr_t dma1_base{0x40026000U};
    std::uintptr_t dma2_base{0x40026400U};
    std::array<std::uint8_t, 8U> dma1_irqs{};
    std::array<std::uint8_t, 8U> dma2_irqs{};
    /// @brief Non-zero selects DMAMUX1 (RM0433 §17). F2/F4 leave this zero and use SxCR.CHSEL.
    std::uintptr_t dmamux1_base{0U};
    /// @brief RM0433 §15.3: both DMA1 and DMA2 can do memory-to-memory. F2/F4 cannot (RM0090
    /// §10.3.1).
    bool dma1_m2m{false};
};

/// @brief RM0433 Table 124 DMAMUX1 inputs used by the H743 SPI, I2C, and ADC drivers.
constexpr std::uint8_t k_h7_dmamux_adc1 = 9U;
constexpr std::uint8_t k_h7_dmamux_i2c1_rx = 33U;
constexpr std::uint8_t k_h7_dmamux_i2c1_tx = 34U;
constexpr std::uint8_t k_h7_dmamux_i2c2_rx = 35U;
constexpr std::uint8_t k_h7_dmamux_i2c2_tx = 36U;
constexpr std::uint8_t k_h7_dmamux_spi1_rx = 37U;
constexpr std::uint8_t k_h7_dmamux_spi1_tx = 38U;
constexpr std::uint8_t k_h7_dmamux_spi2_rx = 39U;
constexpr std::uint8_t k_h7_dmamux_spi2_tx = 40U;
constexpr std::uint8_t k_h7_dmamux_spi3_rx = 61U;
constexpr std::uint8_t k_h7_dmamux_spi3_tx = 62U;
constexpr std::uint8_t k_h7_dmamux_i2c3_rx = 73U;
constexpr std::uint8_t k_h7_dmamux_i2c3_tx = 74U;
constexpr std::uint8_t k_h7_dmamux_spi4_rx = 83U;
constexpr std::uint8_t k_h7_dmamux_spi4_tx = 84U;
constexpr std::uint8_t k_h7_dmamux_spi5_rx = 85U;
constexpr std::uint8_t k_h7_dmamux_spi5_tx = 86U;
constexpr std::uint8_t k_h7_dmamux_adc2 = 10U;
/// RM0433 Table 124 and Table 103. DMAMUX1 request for DMA1 or DMA2, not DMAMUX2.
constexpr std::uint8_t k_h7_dmamux_adc3 = 115U;

extern const stm32_dma_v2_descriptor k_stm32f207_dma_desc;
extern const stm32_dma_v2_descriptor k_stm32f407_dma_desc;
extern const stm32_dma_v2_descriptor k_stm32f746_dma_desc;
extern const stm32_dma_v2_descriptor k_stm32h743_dma_desc;

/// @brief Portable STM32 stream DMA driver (F2/F4 CHSEL, H7 DMAMUX1).
class stm32_dma_v2
{
public:
    static constexpr std::uint32_t k_default_max_polls = 200000U;

    stm32_dma_v2(const stm32_dma_v2_descriptor& desc, core::environment& env,
                 core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init_stream(const hal::dma_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit_stream(hal::dma_controller controller,
                                             hal::dma_stream stream) noexcept;

    [[nodiscard]] std::int32_t start_transfer(hal::dma_controller controller,
                                              hal::dma_stream stream,
                                              std::uintptr_t peripheral_addr,
                                              std::uintptr_t memory_addr, std::uint16_t count,
                                              hal::dma_callback_fn callback, void* arg) noexcept;

    [[nodiscard]] std::int32_t stop_stream(hal::dma_controller controller,
                                           hal::dma_stream stream) noexcept;
    /// @brief Retry disable. k_ok means the caller may reuse the buffer.
    [[nodiscard]] std::int32_t release_stream(hal::dma_controller controller,
                                              hal::dma_stream stream) noexcept;

    [[nodiscard]] bool is_busy(hal::dma_controller controller,
                               hal::dma_stream stream) const noexcept;
    [[nodiscard]] std::uint16_t remaining(hal::dma_controller controller,
                                          hal::dma_stream stream) const noexcept;

    [[nodiscard]] std::int32_t enable_interrupt(hal::dma_controller controller,
                                                hal::dma_stream stream) noexcept;
    [[nodiscard]] std::int32_t disable_interrupt(hal::dma_controller controller,
                                                 hal::dma_stream stream) noexcept;
    [[nodiscard]] std::int32_t clear_flags(hal::dma_controller controller,
                                           std::uint8_t stream_idx) noexcept;

    void handle_irq(std::uint8_t controller_idx, std::uint8_t stream_idx) noexcept;

private:
    struct stream_state
    {
        hal::dma_callback_fn callback{nullptr};
        void* arg{nullptr};
        hal::dma_direction direction{hal::dma_direction::periph_to_memory};
        hal::dma_data_size peripheral_size{hal::dma_data_size::byte};
        hal::dma_data_size memory_size{hal::dma_data_size::byte};
        bool memory_increment{true};
        bool peripheral_increment{false};
        bool half_transfer_interrupt{false};
        bool circular{false};
        bool initialized{false};
        bool invalidate_on_done{false};
        bool held{false};
        std::uintptr_t memory_addr{0U};
        std::size_t memory_bytes{0U};
    };

    [[nodiscard]] static bool valid_controller(hal::dma_controller c) noexcept;
    [[nodiscard]] static bool valid_stream(hal::dma_stream s) noexcept;
    [[nodiscard]] static std::size_t slot_index(std::uint8_t ctrl, std::uint8_t stream) noexcept;
    [[nodiscard]] std::uintptr_t controller_base(hal::dma_controller c) const noexcept;
    [[nodiscard]] std::uint8_t irq_number(std::uint8_t ctrl, std::uint8_t stream) const noexcept;
    void clear_hw_flags(std::uintptr_t base, std::uint8_t stream_idx) noexcept;
    [[nodiscard]] std::int32_t disable_stream_hw(std::uintptr_t base,
                                                 std::uint8_t stream_idx) noexcept;

    const stm32_dma_v2_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<std::array<stream_state, 8U>, 2U> m_streams{};
};

// ── Zynq-7000 PL330 DMAC (UG585 Ch. 9 / ARM DDI0424) ─────────
struct pl330_dma_descriptor
{
    std::uintptr_t base{0xF8003000U};
    std::uint32_t abort_gic_id{45U};
    std::uint32_t event0_gic_id{46U};
};

extern const pl330_dma_descriptor k_zynq7000_pl330_desc;

/// @brief Portable Zynq-7000 PL330 M2M DMA channel-0 driver with bounded nested-loop microcode
///        supporting 1..65535 transfers without buffer overflow, DMAKILL abort, and async IRQs.
class pl330_dma
{
public:
    static constexpr std::uint32_t k_default_max_polls = 1000000U;
    static constexpr std::size_t k_program_capacity = 64U;

    pl330_dma(const pl330_dma_descriptor& desc, core::environment& env,
              core::ownership_registry* ownership = nullptr,
              std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::dma_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit() noexcept;

    /// @brief Build microcode, clean/invalidate caches, and start PL330 channel 0 via DMAGO
    ///        without blocking for transfer completion.
    [[nodiscard]] std::int32_t start_async(std::uintptr_t src_addr, std::uintptr_t dst_addr,
                                           std::uint16_t count, hal::dma_callback_fn callback,
                                           void* arg) noexcept;

    /// @brief Wait boundedly for an active async transfer (via IRQ flag or CS0/FTR0 status).
    [[nodiscard]] std::int32_t
    wait_for_completion(std::uint64_t timeout_us = 1000000U,
                        std::uint32_t max_polls = k_default_max_polls) noexcept;

    /// @brief Execute start_async followed by wait_for_completion (preserves legacy
    /// hal::dma_start).
    [[nodiscard]] std::int32_t
    start_blocking(std::uintptr_t src_addr, std::uintptr_t dst_addr, std::uint16_t count,
                   hal::dma_callback_fn callback, void* arg, std::uint64_t timeout_us = 1000000U,
                   std::uint32_t max_polls = k_default_max_polls) noexcept;

    /// @brief Issue PL330 DMAKILL via DBGINST0/DBGCMD and mark channel idle.
    [[nodiscard]] std::int32_t stop() noexcept;
    /// @brief k_ok only after the channel thread reads Stopped. Otherwise the lease stays.
    [[nodiscard]] std::int32_t release_buffer() noexcept;

    [[nodiscard]] bool is_busy() const noexcept;
    [[nodiscard]] std::uint16_t remaining() const noexcept;
    [[nodiscard]] std::uint32_t last_fault_status() const noexcept;
    [[nodiscard]] std::size_t program_size() const noexcept;
    [[nodiscard]] const std::array<std::uint8_t, k_program_capacity>&
    program_bytes() const noexcept;

    void enable_interrupts() noexcept;
    void disable_interrupts() noexcept;
    void clear_interrupts() noexcept;

    [[nodiscard]] bool handle_irq_by_gic_id(std::uint32_t gic_id) noexcept;

private:
    [[nodiscard]] std::int32_t build_program(std::uint32_t src, std::uint32_t dst,
                                             std::uint16_t count) noexcept;
    [[nodiscard]] std::int32_t exec_debug(std::uint32_t inst0, std::uint32_t inst1) noexcept;
    void finish_transfer(std::uint8_t flags) noexcept;

    alignas(64) std::array<std::uint8_t, k_program_capacity> m_prog{};
    std::size_t m_prog_len{0U};
    std::uint32_t m_prog_pa{0U};
    const pl330_dma_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    hal::dma_config m_cfg{};
    hal::dma_callback_fn m_cb{nullptr};
    void* m_cb_arg{nullptr};
    std::uintptr_t m_dst_addr{0U};
    std::uint16_t m_active_count{0U};
    std::uint32_t m_last_ftr{0U};
    bool m_initialized{false};
    bool m_buffer_unsafe{false};
    volatile bool m_busy{false};
    bool m_irq_armed{false};
    volatile bool m_irq_done{false};
    volatile std::uint8_t m_irq_flags{0U};
};

} // namespace hephaestus::drivers
