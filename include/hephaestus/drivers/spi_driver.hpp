// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file spi_driver.hpp
/// @brief Portable STM32 SPI v1 (F207/F407) and Zynq-7000 Cadence SPI driver classes.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/spi.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 SPI v1 (RM0033 §25 / RM0090 §28 / ES0182 §2.12.1) ──
struct stm32_spi_instance_desc
{
    std::uintptr_t base{0U};
    std::uint8_t irqn{0U};
    hal::dma_controller dma_ctrl{hal::dma_controller::dma2};
    hal::dma_stream rx_stream{hal::dma_stream::stream0};
    hal::dma_channel rx_channel{hal::dma_channel::channel3};
    hal::dma_stream tx_stream{hal::dma_stream::stream3};
    hal::dma_channel tx_channel{hal::dma_channel::channel3};
};

struct stm32_spi_descriptor
{
    std::array<stm32_spi_instance_desc, 3U> instances{};
};

extern const stm32_spi_descriptor k_stm32f207_spi_desc;
extern const stm32_spi_descriptor k_stm32f407_spi_desc;

/// @brief Portable STM32F2/F4 SPI1..SPI3 driver supporting polled, async IRQ, slave, and DMA
///        transfers across all three controllers.
class stm32_spi
{
public:
    static constexpr std::uint32_t k_default_max_polls = 200000U;

    stm32_spi(const stm32_spi_descriptor& desc, core::environment& env, stm32_dma_v2* dma = nullptr,
              core::ownership_registry* ownership = nullptr,
              std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::spi_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::spi_id id) noexcept;

    [[nodiscard]] std::int32_t transfer(hal::spi_id id, const std::uint8_t* tx_data,
                                        std::uint8_t* rx_data, std::size_t length,
                                        std::uint64_t timeout_us = 100000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::uint8_t transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept;

    [[nodiscard]] std::int32_t transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                              std::uint8_t* rx_data, std::size_t length,
                                              hal::spi_callback_fn callback, void* arg) noexcept;

    [[nodiscard]] std::int32_t transfer_dma(hal::spi_id id, const std::uint8_t* tx_data,
                                            std::uint8_t* rx_data, std::size_t length,
                                            std::uint32_t timeout_loops) noexcept;

    [[nodiscard]] std::int32_t slave_rx_interrupt_enable(hal::spi_id id,
                                                         hal::spi_slave_rx_callback_fn callback,
                                                         void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_rx_interrupt_disable(hal::spi_id id) noexcept;
    [[nodiscard]] std::int32_t slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept;

    [[nodiscard]] bool is_async_active(hal::spi_id id) const noexcept;
    [[nodiscard]] std::uint32_t overrun_count(hal::spi_id id) const noexcept;

    void handle_irq(std::uint8_t idx) noexcept;

private:
    struct async_state
    {
        const std::uint8_t* tx_buf{nullptr};
        std::uint8_t* rx_buf{nullptr};
        std::size_t length{0U};
        std::size_t tx_index{0U};
        std::size_t rx_index{0U};
        hal::spi_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool active{false};
    };

    struct slave_state
    {
        hal::spi_slave_rx_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool active{false};
    };

    struct dma_scratch
    {
        std::uint8_t dummy_tx{0xFFU};
        std::uint8_t dummy_rx{0U};
        volatile std::uint8_t rx_flags{0U};
        volatile std::uint8_t tx_flags{0U};
        volatile bool rx_done{false};
        volatile bool tx_done{false};
    };

    [[nodiscard]] static bool valid_id(hal::spi_id id) noexcept;
    static void on_dma_rx(void* arg, std::uint8_t flags) noexcept;
    static void on_dma_tx(void* arg, std::uint8_t flags) noexcept;

    const stm32_spi_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    stm32_dma_v2* m_dma{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<async_state, 3U> m_async{};
    std::array<slave_state, 3U> m_slave{};
    std::array<dma_scratch, 3U> m_dma_scratch{};
    std::array<std::uint32_t, 3U> m_overruns{};
    std::array<bool, 3U> m_initialized{};
};

// ── Zynq-7000 Cadence SPI (UG585 Ch. 17 / App. B.30 / EN247) ─
/// @brief Optional board-level CS/PL-reset/clock hook isolating ZedBoard MIO18 CS borrowing from
///        portable Cadence SPI IP logic.
class cadence_spi_board_hooks
{
public:
    virtual void prepare_clock_and_reset(std::uint8_t inst) noexcept = 0;
    virtual void select_cs_before_transfer(std::uint8_t inst) noexcept = 0;
    virtual void release_cs_after_transfer(std::uint8_t inst) noexcept = 0;

protected:
    ~cadence_spi_board_hooks() noexcept = default;
};

struct cadence_spi_instance_desc
{
    std::uintptr_t base{0U};
    std::uint32_t gic_id{0U};
};

struct cadence_spi_descriptor
{
    std::array<cadence_spi_instance_desc, 2U> instances{};
};

extern const cadence_spi_descriptor k_zynq7000_spi_desc;

/// @brief Portable Zynq-7000 Cadence SPI0/SPI1 driver.
class cadence_spi
{
public:
    static constexpr std::uint32_t k_default_max_polls = 100000U;

    cadence_spi(const cadence_spi_descriptor& desc, core::environment& env,
                cadence_spi_board_hooks* hooks = nullptr,
                core::ownership_registry* ownership = nullptr,
                std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::spi_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::spi_id id) noexcept;

    [[nodiscard]] std::int32_t transfer(hal::spi_id id, const std::uint8_t* tx_data,
                                        std::uint8_t* rx_data, std::size_t length,
                                        std::uint64_t timeout_us = 100000U,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::uint8_t transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept;

    [[nodiscard]] std::int32_t transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                              std::uint8_t* rx_data, std::size_t length,
                                              hal::spi_callback_fn callback, void* arg) noexcept;

    [[nodiscard]] std::int32_t transfer_dma(hal::spi_id id, const std::uint8_t* tx_data,
                                            std::uint8_t* rx_data, std::size_t length,
                                            std::uint32_t timeout_loops) noexcept;

    [[nodiscard]] std::int32_t slave_rx_interrupt_enable(hal::spi_id id,
                                                         hal::spi_slave_rx_callback_fn callback,
                                                         void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_rx_interrupt_disable(hal::spi_id id) noexcept;
    [[nodiscard]] std::int32_t slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept;

    [[nodiscard]] bool is_async_active(hal::spi_id id) const noexcept;
    [[nodiscard]] std::uint32_t fifo_error_count(hal::spi_id id) const noexcept;

    [[nodiscard]] bool handle_irq_by_gic_id(std::uint32_t gic_id) noexcept;

private:
    struct async_state
    {
        const std::uint8_t* tx{nullptr};
        std::uint8_t* rx{nullptr};
        std::size_t len{0U};
        std::size_t idx{0U};
        hal::spi_callback_fn cb{nullptr};
        void* arg{nullptr};
        bool active{false};
    };

    struct slave_state
    {
        hal::spi_slave_rx_callback_fn rx_cb{nullptr};
        void* arg{nullptr};
        std::uint8_t tx_byte{0xFFU};
        bool active{false};
    };

    [[nodiscard]] static std::int32_t instance_of(hal::spi_id id) noexcept;

    const cadence_spi_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    cadence_spi_board_hooks* m_hooks{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<async_state, 2U> m_async{};
    std::array<slave_state, 2U> m_slave{};
    std::array<std::uint32_t, 2U> m_fifo_errors{};
    std::array<bool, 2U> m_ready{};
};

// ── STM32H7 SPI (RM0433 §50) ─────────────────────────────────
struct stm32_spi_h7_instance
{
    std::uintptr_t base{0U};
    std::uint32_t irqn{0U};
    hal::dma_controller dma_ctrl{hal::dma_controller::dma2};
    hal::dma_stream rx_stream{hal::dma_stream::stream0};
    hal::dma_stream tx_stream{hal::dma_stream::stream3};
    std::uint8_t rx_request{0U};
    std::uint8_t tx_request{0U};
    /// False for SPI6: its requests are DMAMUX2/BDMA, not DMA1/2.
    bool dma_supported{false};
};

struct stm32_spi_h7_descriptor
{
    std::array<stm32_spi_h7_instance, 6U> instances{};
};

extern const stm32_spi_h7_descriptor k_stm32h743_spi_desc;

class stm32h7_bdma;

/// @brief STM32H743 SPI1..SPI6 (RM0433 §50.4, §50.11).
/// SPI1..5 use DMAMUX1. SPI6 uses BDMA/DMAMUX2 when a controller is supplied.
class stm32_spi_h7
{
public:
    static constexpr std::uint32_t k_default_max_polls = 200000U;
    static constexpr std::size_t k_instance_count = 6U;

    stm32_spi_h7(const stm32_spi_h7_descriptor& desc, core::environment& env,
                 stm32_dma_v2* dma = nullptr, core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner,
                 stm32h7_bdma* bdma = nullptr) noexcept;

    [[nodiscard]] std::int32_t init(const hal::spi_config& config) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::spi_id id) noexcept;
    [[nodiscard]] std::int32_t transfer(hal::spi_id id, const std::uint8_t* tx_data,
                                        std::uint8_t* rx_data, std::size_t length,
                                        std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::uint8_t transfer_byte(hal::spi_id id, std::uint8_t tx_byte) noexcept;
    [[nodiscard]] std::int32_t transfer_async(hal::spi_id id, const std::uint8_t* tx_data,
                                              std::uint8_t* rx_data, std::size_t length,
                                              hal::spi_callback_fn callback, void* arg) noexcept;
    [[nodiscard]] std::int32_t transfer_dma(hal::spi_id id, const std::uint8_t* tx_data,
                                            std::uint8_t* rx_data, std::size_t length,
                                            std::uint32_t timeout_loops) noexcept;
    [[nodiscard]] std::int32_t slave_rx_interrupt_enable(hal::spi_id id,
                                                         hal::spi_slave_rx_callback_fn callback,
                                                         void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_rx_interrupt_disable(hal::spi_id id) noexcept;
    [[nodiscard]] std::int32_t slave_set_tx_byte(hal::spi_id id, std::uint8_t value) noexcept;
    void handle_irq(std::uint8_t index) noexcept;
    [[nodiscard]] std::int32_t last_async_status(hal::spi_id id) const noexcept;

private:
    struct instance_state
    {
        bool ready{false};
        bool master{true};
        hal::spi_data_size data_size{hal::spi_data_size::bits8};
    };

    struct async_state
    {
        const std::uint8_t* tx{nullptr};
        std::uint8_t* rx{nullptr};
        std::size_t length{0U};
        std::size_t tx_index{0U};
        std::size_t rx_index{0U};
        hal::spi_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool active{false};
        std::int32_t status{hal::error::k_ok};
    };

    struct slave_state
    {
        hal::spi_slave_rx_callback_fn callback{nullptr};
        void* arg{nullptr};
        bool active{false};
    };

    struct dma_scratch
    {
        std::uint8_t rx_flags{0U};
        std::uint8_t tx_flags{0U};
        std::uint8_t dummy_tx{0xFFU};
        std::uint8_t dummy_rx{0U};
    };

    [[nodiscard]] static bool valid_id(hal::spi_id id) noexcept;
    [[nodiscard]] static std::size_t index_of(hal::spi_id id) noexcept;
    static void on_dma_rx(void* arg, std::uint8_t flags) noexcept;
    static void on_dma_tx(void* arg, std::uint8_t flags) noexcept;
    void finish_async(std::size_t idx, std::int32_t status) noexcept;
    [[nodiscard]] std::int32_t transfer_bdma(std::size_t idx, const std::uint8_t* tx_data,
                                             std::uint8_t* rx_data, std::size_t length,
                                             std::uint32_t timeout_loops) noexcept;

    const stm32_spi_h7_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    stm32_dma_v2* m_dma{nullptr};
    stm32h7_bdma* m_bdma{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<instance_state, k_instance_count> m_state{};
    std::array<async_state, k_instance_count> m_async{};
    std::array<slave_state, k_instance_count> m_slave{};
    std::array<dma_scratch, k_instance_count> m_dma_scratch{};
};

} // namespace hephaestus::drivers
