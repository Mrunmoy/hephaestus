// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "board.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/uart.hpp"

int main()
{
    hephaestus::hal::rcc_enable_uart_clock(board::k_console);
    hephaestus::hal::uart_config cfg{};
    cfg.id = board::k_console;
    cfg.baud_rate = 115200U;
    hephaestus::hal::uart_init(cfg);
    hephaestus::hal::uart_write_string(board::k_console, "hephaestus uart hello\n");
    char ch = 0;
    if (hephaestus::hal::uart_try_get_char(board::k_console, &ch))
    {
        hephaestus::hal::uart_put_char(board::k_console, ch);
    }
    return 0;
}
