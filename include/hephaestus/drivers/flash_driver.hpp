// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file flash_driver.hpp
/// @brief Dependency-injected internal Flash (STM32 F2/F4/H7) and Zynq QSPI flash drivers.

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/flash.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief FLASH_SR error bits the F2/F4 driver has always checked: OPERR and bits 2..5.
inline constexpr std::uint32_t k_stm32_flash_v1_sr_errors_f2_f4 = 0x3EU;
/// @brief RM0385 §3.7.5 FLASH_SR: OPERR(1), WRPERR(4), PGAERR(5), PGPERR(6), ERSERR(7).
inline constexpr std::uint32_t k_stm32_flash_v1_sr_errors_f7 = 0xF2U;

/// @brief Immutable descriptor for STM32F2/F4/F7 single-bank internal flash (RM0033 §3,
/// RM0090 §3, RM0385 §3). The trailing fields default to the F2/F4 behaviour.
struct stm32_flash_v1_desc
{
    std::uintptr_t regs_base;
    std::uint32_t flash_start;
    std::uint32_t total_bytes;
    std::uint32_t sector_count;
    std::array<std::uint32_t, 12U> sector_sizes;
    std::uint32_t max_polls;
    /// @brief FLASH_SR bits that abort an operation and are cleared on error.
    std::uint32_t sr_error_mask{k_stm32_flash_v1_sr_errors_f2_f4};
    /// @brief Issue DSB after the STRT or data write before polling BSY (RM0385 §3.3.6/§3.3.7).
    bool dsb_after_write{false};
    /// @brief Invalidate D-cache over erased or programmed flash. Required on Cortex-M7, where
    /// the default memory map caches 0x08000000 and an erase does not update cached lines.
    bool maintain_dcache{false};
};

inline constexpr stm32_flash_v1_desc k_stm32f207_flash_desc{
    0x40023C00U,
    0x08000000U,
    1024U * 1024U,
    12U,
    {16U * 1024U, 16U * 1024U, 16U * 1024U, 16U * 1024U, 64U * 1024U, 128U * 1024U, 128U * 1024U,
     128U * 1024U, 128U * 1024U, 128U * 1024U, 128U * 1024U, 128U * 1024U},
    200000000U,
};

inline constexpr stm32_flash_v1_desc k_stm32f407_flash_desc{
    0x40023C00U,
    0x08000000U,
    1024U * 1024U,
    12U,
    {16U * 1024U, 16U * 1024U, 16U * 1024U, 16U * 1024U, 64U * 1024U, 128U * 1024U, 128U * 1024U,
     128U * 1024U, 128U * 1024U, 128U * 1024U, 128U * 1024U, 128U * 1024U},
    200000000U,
};

/// RM0385 Table 3: STM32F74xxG single bank, 4 x 32 KB, 1 x 128 KB, 3 x 256 KB sectors. x32
/// parallelism (PSIZE = 2) needs VDD 2.7 V..3.6 V, which NUCLEO-F746ZG supplies at 3.3 V.
inline constexpr stm32_flash_v1_desc k_stm32f746_flash_desc{
    0x40023C00U,
    0x08000000U,
    1024U * 1024U,
    8U,
    {32U * 1024U, 32U * 1024U, 32U * 1024U, 32U * 1024U, 128U * 1024U, 256U * 1024U, 256U * 1024U,
     256U * 1024U, 0U, 0U, 0U, 0U},
    200000000U,
    k_stm32_flash_v1_sr_errors_f7,
    true,
    true,
};

/// @brief Portable STM32F2/F4/F7 single-bank NOR flash driver.
/// @note Threading: serialized by caller; rejects unprivileged user-space execution.
class stm32_flash_v1 final
{
public:
    constexpr stm32_flash_v1(const stm32_flash_v1_desc& desc, core::environment& env) noexcept
        : m_desc(desc)
        , m_env(env)
    {
    }

    [[nodiscard]] std::int32_t init() noexcept;
    [[nodiscard]] std::int32_t unlock() noexcept;
    void lock() noexcept;
    [[nodiscard]] std::uint32_t sector_count() const noexcept;
    [[nodiscard]] hal::flash_sector sector_info(std::uint32_t index) const noexcept;
    [[nodiscard]] std::int32_t erase_sector(std::uint32_t index) noexcept;
    [[nodiscard]] std::int32_t erase_range(std::uint32_t address, std::uint32_t length) noexcept;
    [[nodiscard]] std::int32_t program(std::uint32_t address, const void* data,
                                       std::uint32_t length) noexcept;
    [[nodiscard]] std::int32_t set_program_bank(std::uint32_t bank) const noexcept;
    [[nodiscard]] std::int32_t get_boot_bank(std::uint32_t* out_bank) const noexcept;

private:
    [[nodiscard]] std::int32_t wait_idle() noexcept;
    void flush_barriers() noexcept;

    stm32_flash_v1_desc m_desc;
    core::environment& m_env;
};

/// @brief Descriptor for STM32H743 dual-bank internal flash (RM0433 §4).
struct stm32_flash_h7_desc
{
    std::uintptr_t regs_base;
    std::uint32_t bank1_base;
    std::uint32_t bank2_base;
    std::uint32_t bank_bytes;
    std::uint32_t sector_bytes;
    std::uint32_t sectors_per_bank;
    std::uint32_t max_polls;
};

inline constexpr stm32_flash_h7_desc k_stm32h743_flash_desc{
    0x52002000U, 0x08000000U, 0x08100000U, 0x00100000U, 0x00020000U, 8U, 400000000U,
};

/// @brief Portable STM32H7 dual-bank internal flash driver with D-cache invalidation (PM0253 §4.8).
class stm32_flash_h7 final
{
public:
    constexpr stm32_flash_h7(const stm32_flash_h7_desc& desc, core::environment& env) noexcept
        : m_desc(desc)
        , m_env(env)
    {
    }

    [[nodiscard]] std::int32_t init() noexcept;
    [[nodiscard]] std::int32_t unlock() noexcept;
    void lock() noexcept;
    [[nodiscard]] std::uint32_t sector_count() const noexcept;
    [[nodiscard]] hal::flash_sector sector_info(std::uint32_t index) const noexcept;
    [[nodiscard]] std::int32_t erase_sector(std::uint32_t index) noexcept;
    [[nodiscard]] std::int32_t erase_range(std::uint32_t address, std::uint32_t length) noexcept;
    [[nodiscard]] std::int32_t program(std::uint32_t address, const void* data,
                                       std::uint32_t length) noexcept;
    [[nodiscard]] std::int32_t set_program_bank(std::uint32_t bank) noexcept;
    [[nodiscard]] std::int32_t get_boot_bank(std::uint32_t* out_bank) const noexcept;

private:
    [[nodiscard]] std::int32_t wait_idle(std::uint32_t sr_off, std::uint32_t ccr_off) noexcept;
    void invalidate_range_and_barrier(std::uintptr_t addr, std::size_t bytes) noexcept;

    stm32_flash_h7_desc m_desc;
    core::environment& m_env;
    std::uint32_t m_program_bank{1U};
};

/// @brief Optional board/pinmux/SLCR hook for Zynq-7000 PS QSPI (decoupled from controller IP).
class zynq_qspi_board_hooks
{
public:
    virtual void prepare_board_clocks_and_pins(core::mmio_bus& bus) noexcept = 0;

protected:
    ~zynq_qspi_board_hooks() noexcept = default;
};

/// @brief Descriptor for Zynq-7000 PS QSPI controller (UG585 Ch. 12).
struct zynq_qspi_desc
{
    std::uintptr_t base;
    std::uint32_t sector_size;
    std::uint32_t page_size;
    std::uint32_t protected_end;
    std::uint32_t tx_poll_limit;
    std::uint32_t wip_poll_limit;
};

inline constexpr zynq_qspi_desc k_zynq7000_qspi_desc{
    0xE000D000U, 64U * 1024U, 256U, 1024U * 1024U, 1000000U, 5000000U,
};

/// @brief Portable Zynq-7000 PS QSPI NOR flash driver (IO auto-start mode).
class zynq_qspi final
{
public:
    constexpr zynq_qspi(const zynq_qspi_desc& desc, core::environment& env,
                        zynq_qspi_board_hooks* hooks = nullptr) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
    {
    }

    [[nodiscard]] std::int32_t init() noexcept;
    void deinit() noexcept;
    [[nodiscard]] bool is_ready() const noexcept;
    [[nodiscard]] std::int32_t read_id(std::uint8_t id[3]) noexcept;
    [[nodiscard]] std::int32_t read(std::uint32_t addr, void* buf, std::uint32_t len) noexcept;
    [[nodiscard]] std::int32_t erase_sector(std::uint32_t addr) noexcept;
    [[nodiscard]] std::int32_t program_page(std::uint32_t addr, const void* data,
                                            std::uint32_t len) noexcept;

private:
    void cs_assert() noexcept;
    void cs_release() noexcept;
    void drain_rx() noexcept;
    [[nodiscard]] bool wait_tx_empty(std::uint32_t polls) noexcept;
    [[nodiscard]] bool xfer_word(std::uint32_t tx_off, std::uint32_t data,
                                 std::uint32_t* rx_out) noexcept;
    [[nodiscard]] bool xfer_bytes(const std::uint8_t* tx, std::uint8_t* rx,
                                  std::uint32_t len) noexcept;
    [[nodiscard]] bool wait_not_busy(std::uint32_t polls) noexcept;

    zynq_qspi_desc m_desc;
    core::environment& m_env;
    zynq_qspi_board_hooks* m_hooks;
    bool m_ready{false};
};

} // namespace hephaestus::drivers
