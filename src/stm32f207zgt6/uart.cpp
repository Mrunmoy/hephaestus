// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/uart.hpp"

#include "hephaestus/drivers/uart_driver.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "soc_env.hpp"

#include <cstring>
#include <type_traits>

namespace
{
hephaestus::drivers::stm32_uart s_uart{hephaestus::drivers::k_stm32f207_uart_desc,
                                       hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_uart>);

std::uint32_t uart_peripheral_clock(hephaestus::hal::uart_id id) noexcept
{
    switch (id)
    {
        case hephaestus::hal::uart_id::usart1:
        case hephaestus::hal::uart_id::usart6: return g_apb2_clock;
        default: return g_apb1_clock;
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{

void uart_init(const uart_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_uart.init(config, uart_peripheral_clock(config.id));
}

void uart_put_char(uart_id id, char c)
{
    [[maybe_unused]] const std::int32_t rc = s_uart.put_char(id, c);
}

void uart_write(uart_id id, const char* data, std::size_t length)
{
    [[maybe_unused]] const std::int32_t rc = s_uart.write(id, data, length);
}

void uart_write_string(uart_id id, const char* str)
{
    if (str == nullptr)
    {
        return;
    }
    [[maybe_unused]] const std::int32_t rc = s_uart.write(id, str, std::strlen(str));
}

char uart_get_char(uart_id id)
{
    char ch = 0;
    [[maybe_unused]] const std::int32_t rc = s_uart.get_char(id, ch);
    return ch;
}

bool uart_try_get_char(uart_id id, char* c)
{
    return s_uart.try_get_char(id, c);
}

void uart_rx_interrupt_enable(uart_id id, uart_rx_notify_fn notify_fn, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_uart.rx_interrupt_enable(id, notify_fn, arg);
}

void uart_rx_interrupt_disable(uart_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_uart.rx_interrupt_disable(id);
}

std::uint8_t uart_rx_buffer_count(uart_id id)
{
    return s_uart.rx_buffer_count(id);
}

} // namespace hal
} // namespace hephaestus

extern "C" void usart1_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::usart1);
}

extern "C" void usart2_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::usart2);
}

extern "C" void usart3_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::usart3);
}

extern "C" void uart4_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::uart4);
}

extern "C" void uart5_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::uart5);
}

extern "C" void usart6_irq_handler()
{
    s_uart.handle_rx_irq(hephaestus::hal::uart_id::usart6);
}
