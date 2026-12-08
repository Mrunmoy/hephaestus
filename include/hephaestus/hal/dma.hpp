// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file dma.hpp
/// @brief DMA stream setup and transfer.

#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief DMA controller.
// ── types ────────────────────────────────────────────────────
enum class dma_controller : std::uint8_t
{
    dma1 = 0,
    dma2
};

/// @brief DMA stream.
enum class dma_stream : std::uint8_t
{
    stream0 = 0,
    stream1,
    stream2,
    stream3,
    stream4,
    stream5,
    stream6,
    stream7
};

/// @brief DMA channel request.
enum class dma_channel : std::uint8_t
{
    channel0 = 0,
    channel1,
    channel2,
    channel3,
    channel4,
    channel5,
    channel6,
    channel7
};

/// @brief Transfer direction.
enum class dma_direction : std::uint8_t
{
    periph_to_memory = 0,
    memory_to_periph = 1,
    memory_to_memory = 2
};

/// @brief Transfer width.
enum class dma_data_size : std::uint8_t
{
    byte = 0,
    half_word = 1,
    word = 2
};

/// @brief Stream priority.
enum class dma_priority : std::uint8_t
{
    low = 0,
    medium = 1,
    high = 2,
    very_high = 3
};

/// @brief Callback flags OR'd together in the flags argument.
constexpr std::uint8_t k_dma_flag_complete = 0x01;
/// @brief Dma flag error.
constexpr std::uint8_t k_dma_flag_error = 0x02;
/// @brief First half is visible. The engine still owns the buffer while EN stays 1.
constexpr std::uint8_t k_dma_flag_half = 0x04;
/// @brief Second half is visible. Not a terminal completion: EN is still 1.
constexpr std::uint8_t k_dma_flag_full = 0x08;
/// @brief The engine was not observed idle. Do not reuse the buffer.
constexpr std::uint8_t k_dma_flag_held = 0x10;

/// @brief Dma callback fn.
using dma_callback_fn = void (*)(void* arg, std::uint8_t flags);

/// @brief DMA stream configuration.
struct dma_config
{
    dma_controller controller;
    dma_stream stream;
    dma_channel channel;
    dma_direction direction;
    dma_data_size peripheral_size = dma_data_size::byte;
    dma_data_size memory_size = dma_data_size::byte;
    bool peripheral_increment = false;
    bool memory_increment = true;
    dma_priority priority = dma_priority::low;
    bool circular = false;
    bool peripheral_flow = false;
    /// @brief When true, HTIE is set so half-transfer raises k_dma_flag_half.
    bool half_transfer_interrupt = false;
    /// @brief DMAMUX1 request id (RM0433 Table 124). Ignored on F2/F4. Zero means no request.
    std::uint8_t dmamux_request = 0;
};

/// @brief Initialize dma.
/// @param config Peripheral configuration.
// ── transfer ─────────────────────────────────────────────────
void dma_init(const dma_config& config);
/// @brief Start dma.
/// @param controller DMA controller.
/// @param stream DMA stream.
/// @param peripheral_addr Peripheral register address.
/// @param memory_addr Memory buffer address.
/// @param count Number of blocks or transfers.
/// @param callback Completion callback. May run from an interrupt.
/// @param arg Value passed to the callback.
void dma_start(dma_controller controller, dma_stream stream, std::uint32_t peripheral_addr,
               std::uint32_t memory_addr, std::uint16_t count, dma_callback_fn callback, void* arg);
/// @brief Stop dma.
/// @param controller DMA controller.
/// @param stream DMA stream.
void dma_stop(dma_controller controller, dma_stream stream);
/// @brief Report whether the stream is busy.
/// @param controller DMA controller.
/// @param stream DMA stream.
/// @return True when it is busy.
[[nodiscard]] bool dma_is_busy(dma_controller controller, dma_stream stream);

/// @brief Map a busy stream to a status code.
/// @param busy True while the stream is active.
/// @return k_ok on success, or a negative error code.
[[nodiscard]] constexpr std::int32_t dma_busy_to_status(bool busy)
{
    return busy ? ::hephaestus::hal::error::k_busy : ::hephaestus::hal::error::k_ok;
}
/// @brief Return the transfers still remaining.
/// @param controller DMA controller.
/// @param stream DMA stream.
/// @return The number of transfers still remaining.
[[nodiscard]] std::uint16_t dma_remaining(dma_controller controller, dma_stream stream);
/// @brief Enable dma interrupt.
/// @param controller DMA controller.
/// @param stream DMA stream.
// ── interrupt ────────────────────────────────────────────────
void dma_interrupt_enable(dma_controller controller, dma_stream stream);
/// @brief Disable dma interrupt.
/// @param controller DMA controller.
/// @param stream DMA stream.
void dma_interrupt_disable(dma_controller controller, dma_stream stream);
/// @brief Clear the stream interrupt flags.
/// @param controller DMA controller.
/// @param stream DMA stream.
void dma_clear_flags(dma_controller controller, std::uint8_t stream);

/// @brief H743 BDMA memory-to-memory copy (RM0433 §16.6). Other SoCs return k_no_sys.
[[nodiscard]] std::int32_t bdma_copy(const void* src, void* dst, std::uint16_t bytes) noexcept;

/// @brief Arm an H743 BDMA peripheral channel and return without waiting.
/// Other SoCs return k_no_sys. The request is a DMAMUX2 id (RM0433 Table 128).
[[nodiscard]] std::int32_t bdma_arm(std::uint8_t channel, std::uint8_t request,
                                    std::uintptr_t periph, std::uintptr_t mem,
                                    std::uint16_t count) noexcept;

/// @brief Stop an H743 BDMA channel. k_ok means the channel was observed idle.
[[nodiscard]] std::int32_t bdma_stop(std::uint8_t channel) noexcept;

} // namespace hal
} // namespace hephaestus
