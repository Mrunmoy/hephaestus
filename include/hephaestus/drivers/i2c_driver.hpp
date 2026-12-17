// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file i2c_driver.hpp
/// @brief Portable STM32 I2C v1 (F207/F407) and Zynq-7000 Cadence I2C drivers.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/i2c.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

// ── STM32 I2C v1 (RM0033 §23 / RM0090 §27) ───────────────────
struct stm32_i2c_instance_desc
{
    std::uintptr_t base{0U};
    std::uint8_t ev_irqn{0U};
    std::uint8_t er_irqn{0U};
};

struct stm32_i2c_descriptor
{
    std::array<stm32_i2c_instance_desc, 3U> instances{};
    std::uint32_t min_apb1_mhz{2U};
    std::uint32_t max_apb1_mhz{42U};
    bool has_fltr_reg{false};
};

extern const stm32_i2c_descriptor k_stm32f207_i2c_desc;
extern const stm32_i2c_descriptor k_stm32f407_i2c_desc;

/// @brief Portable STM32F2/F4 I2C1..I2C3 driver with bounded timeout recovery (STOP+SWRST),
///        validated APB1 timing, NVIC-enabled async mode, and full slave state machine.
class stm32_i2c_v1
{
public:
    static constexpr std::uint32_t k_default_max_polls = 100000U;
    static constexpr std::size_t k_slave_buffer_size = 256U;

    stm32_i2c_v1(const stm32_i2c_descriptor& desc, core::environment& env,
                 core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    [[nodiscard]] std::int32_t init(const hal::i2c_config& config,
                                    std::uint32_t apb1_clk_hz = 0U) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::i2c_id id) noexcept;

    [[nodiscard]] hal::i2c_error write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                       std::size_t length,
                                       std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                      std::size_t length,
                                      std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error write_read(hal::i2c_id id, std::uint8_t addr,
                                            const std::uint8_t* tx_data, std::size_t tx_length,
                                            std::uint8_t* rx_data, std::size_t rx_length,
                                            std::uint32_t max_polls = k_default_max_polls) noexcept;

    [[nodiscard]] std::int32_t write_async(hal::i2c_id id, std::uint8_t addr,
                                           const std::uint8_t* data, std::size_t length,
                                           hal::i2c_callback_fn callback, void* arg) noexcept;
    [[nodiscard]] std::int32_t read_async(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                          std::size_t length, hal::i2c_callback_fn callback,
                                          void* arg) noexcept;

    [[nodiscard]] std::int32_t slave_init(hal::i2c_id id, std::uint8_t own_addr,
                                          hal::i2c_slave_rx_callback_fn rx_callback,
                                          hal::i2c_slave_tx_callback_fn tx_callback, void* arg,
                                          std::uint32_t apb1_clk_hz = 0U) noexcept;
    [[nodiscard]] std::int32_t slave_enable(hal::i2c_id id) noexcept;
    [[nodiscard]] std::int32_t slave_disable(hal::i2c_id id) noexcept;

    [[nodiscard]] std::uint32_t recovery_count(hal::i2c_id id) const noexcept;
    [[nodiscard]] bool is_async_active(hal::i2c_id id) const noexcept;

    void handle_event_irq(std::uint8_t idx) noexcept;
    void handle_error_irq(std::uint8_t idx) noexcept;

private:
    struct bus_config_cache
    {
        hal::i2c_speed speed{hal::i2c_speed::standard};
        std::uint32_t apb1_hz{0U};
        bool configured{false};
    };

    struct async_state
    {
        const std::uint8_t* tx_buf{nullptr};
        std::uint8_t* rx_buf{nullptr};
        std::size_t length{0U};
        std::size_t index{0U};
        std::uint8_t addr{0U};
        bool is_read{false};
        bool active{false};
        hal::i2c_callback_fn callback{nullptr};
        void* arg{nullptr};
    };

    struct slave_state
    {
        hal::i2c_slave_rx_callback_fn rx_callback{nullptr};
        hal::i2c_slave_tx_callback_fn tx_callback{nullptr};
        void* arg{nullptr};
        std::uint8_t own_addr{0U};
        bool active{false};
        std::array<std::uint8_t, k_slave_buffer_size> rx_buf{};
        std::size_t rx_index{0U};
        std::array<std::uint8_t, k_slave_buffer_size> tx_buf{};
        std::size_t tx_length{0U};
        std::size_t tx_index{0U};
        bool is_tx{false};
    };

    [[nodiscard]] static bool valid_id(hal::i2c_id id) noexcept;
    [[nodiscard]] hal::i2c_error check_errors(std::uintptr_t base) noexcept;
    [[nodiscard]] bool wait_flag(std::uintptr_t base, std::uint32_t reg_off, std::uint32_t bit,
                                 std::uint32_t max_polls) noexcept;
    void recover_bus(std::uint8_t idx) noexcept;
    void apply_timing_registers(std::uintptr_t base, hal::i2c_speed speed,
                                std::uint32_t apb1_clk_hz) noexcept;
    void handle_slave_event_irq(std::uint8_t idx) noexcept;

    const stm32_i2c_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<bus_config_cache, 3U> m_configs{};
    std::array<async_state, 3U> m_async{};
    std::array<slave_state, 3U> m_slave{};
    std::array<std::uint32_t, 3U> m_recoveries{};
};

// ── Zynq-7000 Cadence I2C (UG585 Ch. 20 / EN247) ───────────────
struct cadence_i2c_instance_desc
{
    std::uintptr_t base{0U};
    std::uint32_t gic_id{0U};
};

struct cadence_i2c_descriptor
{
    std::array<cadence_i2c_instance_desc, 2U> instances{};
    std::uint32_t max_standard_scl_hz{90000U}; // EN247 AR59366
    std::uint32_t max_fast_scl_hz{384000U};    // EN247 AR60693 / AR60694
};

extern const cadence_i2c_descriptor k_zynq7000_i2c_desc;

/// @brief Portable Zynq-7000 Cadence I2C0/I2C1 master driver enforcing EN247 SCL caps,
///        TX FIFO timeout pre-ADDR abort, and bounded 255-byte transfer sizes.
class cadence_i2c
{
public:
    static constexpr std::uint32_t k_default_max_polls = 1000000U;
    static constexpr std::size_t k_max_transfer_bytes = 255U;

    cadence_i2c(const cadence_i2c_descriptor& desc, core::environment& env,
                core::ownership_registry* ownership = nullptr,
                std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    /// @brief Solve (divisor_a, divisor_b) per UG585 §20.2.5 keeping SCL <= max_scl_hz.
    [[nodiscard]] static bool compute_divisors(std::uint32_t cpu_1x_hz, std::uint32_t max_scl_hz,
                                               std::uint32_t& out_div_a,
                                               std::uint32_t& out_div_b) noexcept;

    [[nodiscard]] std::int32_t init(const hal::i2c_config& config,
                                    std::uint32_t cpu_1x_hz = 0U) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::i2c_id id) noexcept;

    [[nodiscard]] hal::i2c_error write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                       std::size_t length,
                                       std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                      std::size_t length,
                                      std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error write_read(hal::i2c_id id, std::uint8_t addr,
                                            const std::uint8_t* tx_data, std::size_t tx_length,
                                            std::uint8_t* rx_data, std::size_t rx_length,
                                            std::uint32_t max_polls = k_default_max_polls) noexcept;

    [[nodiscard]] std::int32_t write_async(hal::i2c_id id, std::uint8_t addr,
                                           const std::uint8_t* data, std::size_t length,
                                           hal::i2c_callback_fn callback, void* arg) noexcept;
    [[nodiscard]] std::int32_t read_async(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                          std::size_t length, hal::i2c_callback_fn callback,
                                          void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_init(hal::i2c_id id, std::uint8_t own_addr,
                                          hal::i2c_slave_rx_callback_fn rx_callback,
                                          hal::i2c_slave_tx_callback_fn tx_callback,
                                          void* arg) noexcept;

    [[nodiscard]] std::uint32_t programmed_scl_hz(hal::i2c_id id) const noexcept;
    [[nodiscard]] bool handle_irq_by_gic_id(std::uint32_t gic_id) noexcept;

private:
    [[nodiscard]] static std::int32_t instance_of(hal::i2c_id id) noexcept;
    [[nodiscard]] hal::i2c_error wait_comp_or_error(std::uint8_t inst, std::uintptr_t base,
                                                    std::uint32_t max_polls) noexcept;
    void abort_and_clear_fifo(std::uintptr_t base) noexcept;

    const cadence_i2c_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<bool, 2U> m_ready{};
    std::array<bool, 2U> m_irq_on{};
    std::array<std::uint32_t, 2U> m_scl_hz{};
    std::array<volatile std::uint32_t, 2U> m_latched_isr{};
};

// ── STM32H7 I2C v2 (RM0433 §47) ──────────────────────────────
struct stm32_i2c_v2_instance
{
    std::uintptr_t base{0U};
    std::uint32_t ev_irqn{0U};
};

struct stm32_i2c_v2_descriptor
{
    std::array<stm32_i2c_v2_instance, 4U> instances{};
};

extern const stm32_i2c_v2_descriptor k_stm32f746_i2c_desc;
extern const stm32_i2c_v2_descriptor k_stm32h743_i2c_desc;

class stm32h7_bdma;

/// @brief STM32H743 I2C1..I2C4 (RM0433 §47.4, §47.7, §47.9).
/// I2C4 DMA uses BDMA/DMAMUX2. I2C1..I2C3 return k_no_sys from transfer_bdma.
class stm32_i2c_v2
{
public:
    static constexpr std::uint32_t k_default_max_polls = 200000U;
    static constexpr std::size_t k_instance_count = 4U;
    static constexpr std::size_t k_slave_capacity = 32U;

    stm32_i2c_v2(const stm32_i2c_v2_descriptor& desc, core::environment& env,
                 core::ownership_registry* ownership = nullptr,
                 std::uint32_t owner_id = core::k_kernel_owner,
                 stm32h7_bdma* bdma = nullptr) noexcept;

    [[nodiscard]] std::int32_t init(const hal::i2c_config& config,
                                    std::uint32_t kernel_hz) noexcept;
    [[nodiscard]] std::int32_t deinit(hal::i2c_id id) noexcept;
    [[nodiscard]] hal::i2c_error write(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* data,
                                       std::size_t length,
                                       std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error read(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                      std::size_t length,
                                      std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] hal::i2c_error write_read(hal::i2c_id id, std::uint8_t addr,
                                            const std::uint8_t* tx_data, std::size_t tx_length,
                                            std::uint8_t* rx_data, std::size_t rx_length,
                                            std::uint32_t max_polls = k_default_max_polls) noexcept;
    /// BDMA transfer for I2C4 only. length is 1..255. Other instances return k_no_sys.
    [[nodiscard]] std::int32_t
    transfer_bdma(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length,
                  bool is_read, std::uint32_t max_polls = k_default_max_polls) noexcept;
    [[nodiscard]] std::int32_t write_async(hal::i2c_id id, std::uint8_t addr,
                                           const std::uint8_t* data, std::size_t length,
                                           hal::i2c_callback_fn callback, void* arg) noexcept;
    [[nodiscard]] std::int32_t read_async(hal::i2c_id id, std::uint8_t addr, std::uint8_t* data,
                                          std::size_t length, hal::i2c_callback_fn callback,
                                          void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_init(hal::i2c_id id, std::uint8_t own_addr,
                                          hal::i2c_slave_rx_callback_fn rx_callback,
                                          hal::i2c_slave_tx_callback_fn tx_callback,
                                          void* arg) noexcept;
    [[nodiscard]] std::int32_t slave_enable(hal::i2c_id id) noexcept;
    [[nodiscard]] std::int32_t slave_disable(hal::i2c_id id) noexcept;
    void handle_irq(std::uint8_t index) noexcept;
    [[nodiscard]] std::uint32_t programmed_scl_hz(hal::i2c_id id) const noexcept;

private:
    struct instance_state
    {
        bool ready{false};
        std::uint32_t timingr{0U};
        std::uint32_t scl_hz{0U};
        std::uint32_t cr1_filters{0U};
    };

    struct async_state
    {
        std::uint8_t addr{0U};
        const std::uint8_t* tx{nullptr};
        std::uint8_t* rx{nullptr};
        std::size_t length{0U};
        std::size_t index{0U};
        bool is_read{false};
        bool active{false};
        hal::i2c_callback_fn callback{nullptr};
        void* arg{nullptr};
    };

    struct slave_state
    {
        hal::i2c_slave_rx_callback_fn rx_callback{nullptr};
        hal::i2c_slave_tx_callback_fn tx_callback{nullptr};
        void* arg{nullptr};
        bool active{false};
        std::array<std::uint8_t, k_slave_capacity> rx{};
        std::array<std::uint8_t, k_slave_capacity> tx{};
        std::size_t rx_len{0U};
        std::size_t tx_len{0U};
        std::size_t tx_index{0U};
    };

    [[nodiscard]] static bool valid_id(hal::i2c_id id) noexcept;
    [[nodiscard]] static std::size_t index_of(hal::i2c_id id) noexcept;
    [[nodiscard]] hal::i2c_error transfer(hal::i2c_id id, std::uint8_t addr, const std::uint8_t* tx,
                                          std::size_t tx_len, std::uint8_t* rx, std::size_t rx_len,
                                          std::uint32_t max_polls) noexcept;
    void arm_async_chunk(std::size_t idx) noexcept;
    void finish_async(std::size_t idx, hal::i2c_error err) noexcept;

    const stm32_i2c_v2_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    stm32h7_bdma* m_bdma{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<instance_state, k_instance_count> m_state{};
    std::array<async_state, k_instance_count> m_async{};
    std::array<slave_state, k_instance_count> m_slave{};
};

} // namespace hephaestus::drivers
