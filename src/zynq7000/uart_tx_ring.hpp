// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file uart_tx_ring.hpp
/// @brief Transmit byte ring for one UART.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
/// @brief Byte queue between console writers and the UART FIFO. One slot stays empty so head ==
/// tail means empty.
// ── types ────────────────────────────────────────────────────
struct uart_tx_ring
{
    /// @brief Size.
    static constexpr std::uint32_t k_size = 256;
    /// @brief Mask.
    static constexpr std::uint32_t k_mask = k_size - 1;

    std::uint8_t buf[k_size]{};
    volatile std::uint16_t head = 0;
    volatile std::uint16_t tail = 0;

    /// @brief Report whether the ring is empty.
    /// @return True on success.
    [[nodiscard]] bool empty() const
    {
        return head == tail;
    }

    /// @brief Report whether the ring is full.
    /// @return True on success.
    [[nodiscard]] bool full() const
    {
        return ((head + 1u) & k_mask) == tail;
    }

    /// @brief Push one byte into the ring.
    /// @param byte Byte to push or pop.
    /// @return True on success.
    [[nodiscard]] bool push(std::uint8_t byte)
    {
        const std::uint16_t next = static_cast<std::uint16_t>((head + 1u) & k_mask);
        if (next == tail)
        {
            return false;
        }
        buf[head] = byte;
        head = next;
        return true;
    }

    /// @brief Pop one byte from the ring.
    /// @param byte Byte to push or pop.
    /// @return True on success.
    [[nodiscard]] bool pop(std::uint8_t* byte)
    {
        if (head == tail || byte == nullptr)
        {
            return false;
        }
        *byte = buf[tail];
        tail = static_cast<std::uint16_t>((tail + 1u) & k_mask);
        return true;
    }
};
} // namespace hal
} // namespace hephaestus
