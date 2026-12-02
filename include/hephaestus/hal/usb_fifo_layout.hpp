// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_fifo_layout.hpp
/// @brief USB endpoint FIFO sizes.

#include <cstdint>

namespace hephaestus
{
namespace hal
{
namespace usb
{
/// @brief Otg fs fifo words.
// ── sizes ────────────────────────────────────────────────────
static constexpr std::uint32_t k_otg_fs_fifo_words = 320;
/// @brief Bulk ep1 tx fifo words.
static constexpr std::uint32_t k_bulk_ep1_tx_fifo_words = 96;
/// @brief Bulk tx fifo words.
static constexpr std::uint32_t k_bulk_tx_fifo_words = k_bulk_ep1_tx_fifo_words;
} // namespace usb
} // namespace hal
} // namespace hephaestus
