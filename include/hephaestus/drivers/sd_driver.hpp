// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sd_driver.hpp
/// @brief Dependency-injected SD host drivers (STM32F2/F4 SDIO, STM32H7 SDMMC1+IDMA,
///        Zynq-7000 SDHCI, and STM32 SPI-mode SD host).

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"
#include "hephaestus/drivers/gpio_driver.hpp"
#include "hephaestus/drivers/spi_driver.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "hephaestus/hal/sdio.hpp"

#include <array>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Optional board/pinmux/clock hook for STM32F2/F4 SDIO.
class stm32_sdio_board_hooks
{
public:
    virtual void prepare_pins_and_clocks(core::mmio_bus& bus) noexcept = 0;

protected:
    ~stm32_sdio_board_hooks() noexcept = default;
};

struct stm32_sdio_desc
{
    std::uintptr_t sdio_base;
    std::uint32_t cmd_timeout_polls;
    std::uint8_t data_clkdiv;
    std::uint8_t ident_clkdiv;
};

inline constexpr stm32_sdio_desc k_stm32f207_sdio_desc{
    0x40012C00U,
    500000U,
    2U,
    118U,
};

inline constexpr stm32_sdio_desc k_stm32f407_sdio_desc{
    0x40012C00U,
    500000U,
    2U,
    118U,
};

/// RM0385 §35: SDMMC1 keeps the F4 SDIO register map at 0x40012C00 (ES0290 §2.12).
/// SDMMCCLK is 48 MHz from PLL48CLK, the same rate F4 feeds SDIOCLK, so the dividers match.
inline constexpr stm32_sdio_desc k_stm32f746_sdmmc1_desc{
    0x40012C00U,
    500000U,
    2U,
    118U,
};

/// @brief Shared STM32F2/F4 SDIO controller driver implementing hal::sd_host (RM0033 §26 / RM0090
/// §29).
class stm32_sdio final : public hal::sd_host
{
public:
    constexpr stm32_sdio(const stm32_sdio_desc& desc, core::environment& env,
                         stm32_dma_v2* dma = nullptr,
                         stm32_sdio_board_hooks* hooks = nullptr) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_dma(dma)
        , m_hooks(hooks)
    {
    }

    [[nodiscard]] hal::sdio_error bringup() noexcept;
    void set_transfer_mode(hal::sdio_transfer_mode mode) noexcept;
    [[nodiscard]] hal::sdio_transfer_mode transfer_mode() const noexcept;
    [[nodiscard]] std::uint32_t dma_fallback_count() const noexcept;
    void note_dma_fallback() noexcept;

    [[nodiscard]] hal::sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                               hal::sd_response_type resp) noexcept override;
    [[nodiscard]] std::uint32_t response(std::uint8_t word_index) const noexcept override;
    [[nodiscard]] hal::sdio_error set_data_clock() noexcept override;
    [[nodiscard]] hal::sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_read_transfer(std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    [[nodiscard]] hal::sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    void finish_transfer() noexcept override;
    void abort_transfer() noexcept override;
    [[nodiscard]] bool dma_failed_need_retry() const noexcept override;
    void clear_dma_retry() noexcept override;

private:
    void cleanup() noexcept;
    [[nodiscard]] bool start_dma(hal::dma_direction dir) noexcept;
    [[nodiscard]] bool stop_dma() noexcept;
    [[nodiscard]] hal::sdio_error finish_dma(hal::sdio_error err) noexcept;
    [[nodiscard]] hal::sdio_error read_fifo_block(std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error write_fifo_block(const std::uint8_t* buf) noexcept;

    stm32_sdio_desc m_desc;
    core::environment& m_env;
    stm32_dma_v2* m_dma;
    stm32_sdio_board_hooks* m_hooks;
    alignas(32) std::array<std::uint8_t, 512U> m_dma_bounce{};
    std::array<std::uint32_t, 4U> m_last_resp{};
    hal::sdio_transfer_mode m_mode{hal::sdio_transfer_mode::poll};
    std::uint32_t m_dma_fallback{0U};
    std::uint32_t m_byte_count{0U};
    bool m_use_dma{false};
    bool m_dma_failed_need_retry{false};
};

/// @brief Optional board hook for STM32H743 SDMMC1 clocks and GPIO pins.
class stm32_sdmmc_board_hooks
{
public:
    virtual void prepare_pins_and_clocks(core::mmio_bus& bus) noexcept = 0;

protected:
    ~stm32_sdmmc_board_hooks() noexcept = default;
};

struct stm32_sdmmc_h7_desc
{
    std::uintptr_t sdmmc_base;
    std::uint32_t cmd_timeout_polls;
    std::uint32_t data_timeout_polls;
    std::uint16_t ident_clkdiv;
    std::uint16_t data_clkdiv;
};

inline constexpr stm32_sdmmc_h7_desc k_stm32h743_sdmmc_desc{
    0x52007000U, 500000U, 4000000U, 250U, 8U,
};

/// @brief Portable STM32H743 SDMMC1 + IDMA host driver with D-cache maintenance (RM0433 §54/55,
/// PM0253).
class stm32_sdmmc_h7 final : public hal::sd_host
{
public:
    constexpr stm32_sdmmc_h7(const stm32_sdmmc_h7_desc& desc, core::environment& env,
                             stm32_sdmmc_board_hooks* hooks = nullptr) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
    {
    }

    [[nodiscard]] hal::sdio_error bringup() noexcept;
    void set_transfer_mode(hal::sdio_transfer_mode mode) noexcept;
    [[nodiscard]] hal::sdio_transfer_mode transfer_mode() const noexcept;
    [[nodiscard]] std::uint32_t dma_fallback_count() const noexcept;
    void note_dma_fallback() noexcept;

    [[nodiscard]] hal::sdio_error idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error idma_write_block(std::uint32_t addr,
                                                   const std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error idma_read_blocks(std::uint32_t addr, std::uint8_t* buf,
                                                   std::uint32_t block_count) noexcept;
    [[nodiscard]] hal::sdio_error idma_write_blocks(std::uint32_t addr, const std::uint8_t* buf,
                                                    std::uint32_t block_count) noexcept;
    void set_rca(std::uint32_t rca) noexcept;
    [[nodiscard]] std::uint32_t rca() const noexcept;
    [[nodiscard]] std::uint32_t idma_transfer_count() const noexcept;
    [[nodiscard]] hal::sdio_error set_bus_width_4bit(bool enable_4bit) noexcept;

    [[nodiscard]] hal::sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                               hal::sd_response_type resp) noexcept override;
    [[nodiscard]] std::uint32_t response(std::uint8_t word_index) const noexcept override;
    [[nodiscard]] hal::sdio_error set_data_clock() noexcept override;
    [[nodiscard]] hal::sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_read_transfer(std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    [[nodiscard]] hal::sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    void finish_transfer() noexcept override;
    void abort_transfer() noexcept override;
    [[nodiscard]] bool dma_failed_need_retry() const noexcept override;
    void clear_dma_retry() noexcept override;

private:
    void cleanup() noexcept;
    void config_data(std::uint32_t byte_length, bool card_to_host) noexcept;
    [[nodiscard]] hal::sdio_error wait_data_end() noexcept;
    [[nodiscard]] hal::sdio_error wait_cmd_short(std::uint8_t index, std::uint32_t arg,
                                                 bool cmd_trans, bool cmd_stop) noexcept;
    [[nodiscard]] hal::sdio_error wait_card_tran_ready() noexcept;
    [[nodiscard]] hal::sdio_error read_fifo_block(std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error write_fifo_block(const std::uint8_t* buf) noexcept;

    stm32_sdmmc_h7_desc m_desc;
    core::environment& m_env;
    stm32_sdmmc_board_hooks* m_hooks;
    alignas(32) std::array<std::uint8_t, 512U> m_idma_bounce{};
    std::array<std::uint32_t, 4U> m_last_resp{};
    hal::sdio_transfer_mode m_mode{hal::sdio_transfer_mode::dma};
    std::uint32_t m_dma_fallback{0U};
    std::uint32_t m_idma_transfers{0U};
    std::uint32_t m_byte_count{0U};
    std::uint32_t m_rca{0U};
    bool m_use_dma{false};
    bool m_dma_failed_need_retry{false};
    bool m_cmd_trans_armed{false};
    bool m_idma_held{false};
    bool m_bus_4bit{false};

    [[nodiscard]] hal::sdio_error stop_idma() noexcept;
    void recover_idma_error(bool has_r1, bool force_cmd12) noexcept;
};

/// @brief Optional board hook for Zynq-7000 SD0 clocks, MIO40..47, WP/CD sense.
class zynq_sdhci_board_hooks
{
public:
    virtual void prepare_clocks_and_mio(core::mmio_bus& bus) noexcept = 0;
    [[nodiscard]] virtual bool is_card_inserted_mio(core::mmio_bus& bus) noexcept = 0;

protected:
    ~zynq_sdhci_board_hooks() noexcept = default;
};

struct zynq_sdhci_desc
{
    std::uintptr_t sdio_base;
    std::uint32_t gic_irq;
    std::uint32_t default_base_clock_mhz;
    std::uint32_t poll_timeout;
};

inline constexpr zynq_sdhci_desc k_zynq7000_sdhci_desc{
    0xE0100000U,
    56U,
    50U,
    2000000U,
};

/// @brief Portable Zynq-7000 SD0 SDHCI host driver (UG585 Ch. 13, App. B.29).
class zynq_sdhci final : public hal::sd_host
{
public:
    constexpr zynq_sdhci(const zynq_sdhci_desc& desc, core::environment& env,
                         zynq_sdhci_board_hooks* hooks = nullptr) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
    {
    }

    [[nodiscard]] hal::sdio_error bringup() noexcept;
    [[nodiscard]] bool card_inserted() noexcept;
    void set_card_info(const hal::sdio_card_info& info, bool present) noexcept;
    [[nodiscard]] hal::sdio_error set_transfer_mode(hal::sdio_transfer_mode mode) noexcept;
    [[nodiscard]] hal::sdio_transfer_mode transfer_mode() const noexcept;
    [[nodiscard]] hal::sdio_error read_block_sdma(std::uint32_t card_arg,
                                                  std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error write_block_sdma(std::uint32_t card_arg,
                                                   const std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error read_blocks_sdma(std::uint32_t card_arg, std::uint8_t* buf,
                                                   std::uint32_t block_count) noexcept;
    [[nodiscard]] hal::sdio_error write_blocks_sdma(std::uint32_t card_arg, const std::uint8_t* buf,
                                                    std::uint32_t block_count) noexcept;
    [[nodiscard]] std::uint32_t dma_fallback_count() const noexcept;
    void note_dma_fallback() noexcept;
    [[nodiscard]] std::uint32_t stage() const noexcept;
    bool handle_irq_by_gic_id(std::uint32_t gic_id) noexcept;

    [[nodiscard]] hal::sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                               hal::sd_response_type resp) noexcept override;
    [[nodiscard]] std::uint32_t response(std::uint8_t word_index) const noexcept override;
    [[nodiscard]] hal::sdio_error set_data_clock() noexcept override;
    [[nodiscard]] hal::sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_read_transfer(std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    [[nodiscard]] hal::sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept override;
    [[nodiscard]] hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override;
    void finish_transfer() noexcept override;
    void abort_transfer() noexcept override;

private:
    void soft_reset_all() noexcept;
    [[nodiscard]] bool soft_reset_dat() noexcept;
    void recover_cmd_line() noexcept;
    void clear_data_status() noexcept;
    void reset_dat_or_hold() noexcept;
    void soft_reset_cmd_dat() noexcept;
    void clear_interrupts() noexcept;
    [[nodiscard]] bool set_sd_clock_hz(std::uint32_t target_hz) noexcept;
    [[nodiscard]] bool wait_inhibit_clear(bool wait_dat) noexcept;
    [[nodiscard]] hal::sdio_error wait_dat0_ready() noexcept;
    [[nodiscard]] hal::sdio_error send_cmd_raw(std::uint32_t index, std::uint32_t arg,
                                               std::uint32_t cmd_flags, std::uint32_t xfer_mode,
                                               bool wait_dat) noexcept;
    [[nodiscard]] hal::sdio_error program_sdma(std::uintptr_t addr, bool is_read,
                                               std::uint32_t block_count) noexcept;
    [[nodiscard]] hal::sdio_error send_app_cmd(std::uint32_t rca, std::uint32_t acmd_index,
                                               std::uint32_t arg, std::uint32_t cmd_flags) noexcept;
    [[nodiscard]] hal::sdio_error read_buffer_block(std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error write_buffer_block(const std::uint8_t* buf) noexcept;
    [[nodiscard]] hal::sdio_error wait_transfer_complete(bool is_write) noexcept;

    zynq_sdhci_desc m_desc;
    core::environment& m_env;
    zynq_sdhci_board_hooks* m_hooks;
    hal::sdio_card_info m_card_info{};
    bool m_card_present{false};
    bool m_host_ready{false};
    bool m_irq_on{false};
    volatile std::uint32_t m_latched_int{0U};
    std::uint32_t m_base_clock_hz{50000000U};
    std::uint32_t m_stage{0U};
    std::uint32_t m_dma_fallback{0U};
    std::uint32_t m_rca{0U};
    std::uint32_t m_pending_xfer{0U};
    std::uint32_t m_pending_card_arg{0U};
    hal::sdio_transfer_mode m_mode{hal::sdio_transfer_mode::poll};
    bool m_multi_block{false};
    std::uint32_t m_short_resp{0U};
    std::array<std::uint32_t, 4U> m_long_resp{};
    bool m_long_valid{false};
    bool m_data_armed{false};
    bool m_is_write{false};
    bool m_dat_unknown{false};
    bool m_resp_held{false};
};

/// @brief Descriptor for STM32 SPI-mode SD host pipe (clocking tailored per SoC APB2).
struct stm32_sd_spi_desc
{
    hal::spi_id spi;
    hal::gpio_port port;
    std::uint8_t cs_pin;
    std::uint8_t sck_pin;
    std::uint8_t miso_pin;
    std::uint8_t mosi_pin;
    std::uint8_t af;
    hal::spi_baud_prescaler
        init_prescaler; ///< ~234 kHz (F2 APB2 60MHz) or ~328 kHz (F4 APB2 84MHz)
    hal::spi_baud_prescaler data_prescaler; ///< ~7.5 MHz (F2) or ~10.5 MHz (F4)
};

inline constexpr stm32_sd_spi_desc k_stm32f207_sd_spi_desc{
    hal::spi_id::spi1,
    hal::gpio_port::A,
    4U,
    5U,
    6U,
    7U,
    5U,
    hal::spi_baud_prescaler::div256, // 60 MHz / 256 = 234.4 kHz <= 400 kHz
    hal::spi_baud_prescaler::div8,   // 60 MHz / 8 = 7.5 MHz
};

inline constexpr stm32_sd_spi_desc k_stm32f407_sd_spi_desc{
    hal::spi_id::spi1,
    hal::gpio_port::A,
    4U,
    5U,
    6U,
    7U,
    5U,
    hal::spi_baud_prescaler::div256, // 84 MHz / 256 = 328.1 kHz <= 400 kHz
    hal::spi_baud_prescaler::div8,   // 84 MHz / 8 = 10.5 MHz
};

/// F746: SPI1 runs from the 108 MHz APB2, where /256 (422 kHz) exceeds the 400 kHz SD identify
/// limit, so SD-over-SPI uses SPI3 on the 54 MHz APB1 (PC10 SCK, PC11 MISO, PC12 MOSI, AF6;
/// RM0385 §2.2.2, DS10916 Table 12). PC10..PC12 are shared with SDMMC1: use one or the other.
inline constexpr stm32_sd_spi_desc k_stm32f746_sd_spi_desc{
    hal::spi_id::spi3,
    hal::gpio_port::C,
    9U,
    10U,
    11U,
    12U,
    6U,
    hal::spi_baud_prescaler::div256, // 54 MHz / 256 = 210.9 kHz <= 400 kHz
    hal::spi_baud_prescaler::div8,   // 54 MHz / 8 = 6.75 MHz
};

/// @brief Portable STM32 SPI-mode SD host adapter implementing hal::sd_spi_host.
class stm32_sd_spi final : public hal::sd_spi_host
{
public:
    constexpr stm32_sd_spi(const stm32_sd_spi_desc& desc, core::environment& env, stm32_spi& spi,
                           stm32_gpio_driver& gpio) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_spi(spi)
        , m_gpio(gpio)
    {
    }

    [[nodiscard]] hal::sdio_error bringup() noexcept;

    void select() noexcept override;
    void deselect() noexcept override;
    void idle_clocks(std::uint32_t n) noexcept override;
    [[nodiscard]] std::uint8_t transfer(std::uint8_t tx) noexcept override;
    [[nodiscard]] hal::sdio_error set_init_clock() noexcept override;
    [[nodiscard]] hal::sdio_error set_data_clock() noexcept override;
    void settle_after_power() noexcept override;

private:
    [[nodiscard]] hal::sdio_error configure_spi(hal::spi_baud_prescaler prescaler) noexcept;

    stm32_sd_spi_desc m_desc;
    core::environment& m_env;
    stm32_spi& m_spi;
    stm32_gpio_driver& m_gpio;
};

} // namespace hephaestus::drivers
