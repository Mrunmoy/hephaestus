// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once

#include "hephaestus/hal/uart.hpp"

#include <cstdint>

namespace board
{
inline constexpr bool k_has_led = false;
inline constexpr hephaestus::hal::uart_id k_console = hephaestus::hal::uart_id::uart0;
inline constexpr char k_board_name[] = "zedboard";
} // namespace board
