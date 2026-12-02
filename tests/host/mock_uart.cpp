// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock UART implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/uart.cpp at link time.

#include "hephaestus/hal/uart.hpp"
#include "mock_registers.hpp"

#include <cstring>

// ── mocks ────────────────────────────────────────────────────
namespace hephaestus
{
namespace hal
{
void uart_init(const uart_config& config)
{
    ::hephaestus::test::g_uart_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        config.baud_rate,
        config.local_loopback,
    });
}

void uart_put_char(uart_id id, char c)
{
    ::hephaestus::test::g_uart_put_char_calls.push_back({
        static_cast<std::uint8_t>(id),
        c,
    });
}

void uart_write(uart_id id, const char* data, std::size_t length)
{
    for (std::size_t i = 0; i < length; ++i)
    {
        uart_put_char(id, data[i]);
    }
}

void uart_write_string(uart_id id, const char* str)
{
    uart_write(id, str, std::strlen(str));
}

char uart_get_char([[maybe_unused]] uart_id id)
{
    if (::hephaestus::test::g_uart_rx_read_pos < ::hephaestus::test::g_uart_rx_buffer.size())
    {
        return ::hephaestus::test::g_uart_rx_buffer[::hephaestus::test::g_uart_rx_read_pos++];
    }
    return '\0';
}

bool uart_try_get_char([[maybe_unused]] uart_id id, char* c)
{
    if (::hephaestus::test::g_uart_rx_read_pos < ::hephaestus::test::g_uart_rx_buffer.size())
    {
        *c = ::hephaestus::test::g_uart_rx_buffer[::hephaestus::test::g_uart_rx_read_pos++];
        return true;
    }
    return false;
}

void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg)
{
    ::hephaestus::test::g_uart_rx_enable_calls.push_back({
        static_cast<std::uint8_t>(id),
        reinterpret_cast<void*>(notify_fn),
        arg,
    });
    ::hephaestus::test::g_uart_rx_interrupt_enabled = true;
}

void uart_rx_interrupt_disable([[maybe_unused]] uart_id id)
{
    ::hephaestus::test::g_uart_rx_interrupt_enabled = false;
    ++::hephaestus::test::g_uart_rx_interrupt_disable_count;
}

std::uint8_t uart_rx_buffer_count([[maybe_unused]] uart_id id)
{
    if (::hephaestus::test::g_uart_rx_read_pos >= ::hephaestus::test::g_uart_rx_buffer.size())
    {
        return 0;
    }
    return static_cast<std::uint8_t>(::hephaestus::test::g_uart_rx_buffer.size() -
                                     ::hephaestus::test::g_uart_rx_read_pos);
}
} // namespace hal
} // namespace hephaestus
