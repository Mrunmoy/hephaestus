// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sd_host.hpp
/// @brief Hephaestus-native SD host-controller mechanisms (no Atlas types).
/// @note Elysium façades adapt this to elysium::sd::host_controller / spi_host.

#include "hephaestus/hal/sdio.hpp"

#include <cstdint>

namespace hephaestus::hal
{

/// @brief Expected command response shape for the controller command engine.
enum class sd_response_type : std::uint8_t
{
    none,    ///< No response (e.g. CMD0).
    short_r, ///< 48-bit response with CRC (R1/R6/R7).
    r3,      ///< 48-bit OCR response without CRC (ACMD41).
    long_r,  ///< 136-bit response (CID/CSD).
};

/// @brief Hardware mechanisms only: command engine + data path.
/// @note Threading: single context. Card protocol owns sequencing (Atlas/Elysium).
class sd_host
{
public:
    [[nodiscard]] virtual sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                                  sd_response_type resp) noexcept = 0;

    [[nodiscard]] virtual std::uint32_t response(std::uint8_t word_index) const noexcept = 0;

    [[nodiscard]] virtual sdio_error set_data_clock() noexcept = 0;

    [[nodiscard]] virtual sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept = 0;

    [[nodiscard]] virtual sdio_error complete_read_transfer(std::uint8_t* buf,
                                                            std::uint32_t block_count) noexcept = 0;

    [[nodiscard]] virtual sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept = 0;

    [[nodiscard]] virtual sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept = 0;

    virtual void finish_transfer() noexcept = 0;

    virtual void abort_transfer() noexcept = 0;

    /// @brief Optional DMA→poll retry latch (F4/H7). Default: never.
    [[nodiscard]] virtual bool dma_failed_need_retry() const noexcept
    {
        return false;
    }

    virtual void clear_dma_retry() noexcept {}

protected:
    ~sd_host() noexcept = default;
};

/// @brief SPI master + CS mechanisms for SPI-mode SD (no Atlas types).
class sd_spi_host
{
public:
    virtual void select() noexcept = 0;
    virtual void deselect() noexcept = 0;
    virtual void idle_clocks(std::uint32_t n) noexcept = 0;
    [[nodiscard]] virtual std::uint8_t transfer(std::uint8_t tx) noexcept = 0;
    [[nodiscard]] virtual sdio_error set_init_clock() noexcept = 0;
    [[nodiscard]] virtual sdio_error set_data_clock() noexcept = 0;
    virtual void settle_after_power() noexcept = 0;

protected:
    ~sd_spi_host() noexcept = default;
};

/// @brief Controller bring-up before card protocol (clocks, pins, power, host reset).
[[nodiscard]] sdio_error sdio_hw_bringup() noexcept;

/// @brief Access the SoC SD host mechanism object.
[[nodiscard]] sd_host& sdio_hw_host() noexcept;

/// @brief SPI-SD controller bring-up (pins/clocks). Stub SoCs return unsupported.
[[nodiscard]] sdio_error sd_spi_hw_bringup() noexcept;

/// @brief Access the SoC SPI-SD host pipe.
[[nodiscard]] sd_spi_host& sd_spi_hw_host() noexcept;

/// @brief Increment the DMA-fallback counter (façade/observability).
void sdio_hw_note_dma_fallback() noexcept;

/// @brief Optional H7 IDMA single-block read. Unsupported on other SoCs.
[[nodiscard]] sdio_error sdio_hw_idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept;

/// @brief Optional H7 IDMA multi-block read (CMD18 + IDMA + CMD12). Unsupported on other SoCs.
[[nodiscard]] sdio_error sdio_hw_idma_read_blocks(std::uint32_t addr, std::uint8_t* buf,
                                                  std::uint32_t block_count) noexcept;

/// @brief Zynq multi-block SDMA read (CMD18). Other SoCs return unsupported.
[[nodiscard]] sdio_error sdio_hw_sdma_read_blocks(std::uint32_t card_arg, std::uint8_t* buf,
                                                  std::uint32_t block_count) noexcept;

/// @brief Optional H7 IDMA single-block write (data path only; caller waits Tran).
[[nodiscard]] sdio_error sdio_hw_idma_write_block(std::uint32_t addr,
                                                  const std::uint8_t* buf) noexcept;

/// @brief Optional H7 IDMA multi-block write (CMD25 + IDMA + CMD12 + Tran wait).
/// Unsupported on other SoCs.
[[nodiscard]] sdio_error sdio_hw_idma_write_blocks(std::uint32_t addr, const std::uint8_t* buf,
                                                   std::uint32_t block_count) noexcept;

/// @brief Zynq façade sync for cached card info / present latch.
void sdio_hw_set_card_info(const sdio_card_info& info, bool present) noexcept;

/// @brief Live CD sense where the controller/board provides it (Zynq).
[[nodiscard]] bool sdio_hw_card_inserted() noexcept;

} // namespace hephaestus::hal
