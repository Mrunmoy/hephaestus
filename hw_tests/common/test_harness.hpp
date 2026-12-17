// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file test_harness.hpp
/// @brief Freestanding machine-parseable UART reporter & helpers for bare-metal validation suites.

#include "hephaestus/hal/uart.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::hw_test
{

inline void write_str(hal::uart_id uart, const char* msg) noexcept
{
    if (msg == nullptr)
    {
        return;
    }
    // One character per call: uart_write_string() holds the IRQ lock for the whole string
    // (~4 ms for a 45-character line at 115200 baud). A watchdog fed from its early-wakeup IRQ
    // has one WWDG tick (606 us on the F746 image) to refresh, so a whole-line lock resets it.
    // put_char holds the lock for one character (~87 us).
    for (const char* c = msg; *c != '\0'; ++c)
    {
        hal::uart_put_char(uart, *c);
    }
}

inline void write_u32(hal::uart_id uart, std::uint32_t value) noexcept
{
    if (value == 0U)
    {
        hal::uart_put_char(uart, '0');
        return;
    }
    char buf[10]{};
    std::size_t pos = 0U;
    while (value > 0U && pos < sizeof(buf))
    {
        buf[pos++] = static_cast<char>('0' + (value % 10U));
        value /= 10U;
    }
    while (pos > 0U)
    {
        --pos;
        hal::uart_put_char(uart, buf[pos]);
    }
}

inline void write_i32(hal::uart_id uart, std::int32_t value) noexcept
{
    if (value < 0)
    {
        hal::uart_put_char(uart, '-');
        const std::uint32_t mag = static_cast<std::uint32_t>(-(static_cast<std::int64_t>(value)));
        write_u32(uart, mag);
        return;
    }
    write_u32(uart, static_cast<std::uint32_t>(value));
}

inline void write_hex8(hal::uart_id uart, std::uint8_t value) noexcept
{
    constexpr const char* k_hex = "0123456789ABCDEF";
    hal::uart_put_char(uart, k_hex[(value >> 4U) & 0xFU]);
    hal::uart_put_char(uart, k_hex[value & 0xFU]);
}

inline void write_hex16(hal::uart_id uart, std::uint16_t value) noexcept
{
    constexpr const char* k_hex = "0123456789ABCDEF";
    for (int shift = 12; shift >= 0; shift -= 4)
    {
        hal::uart_put_char(uart, k_hex[(value >> static_cast<unsigned>(shift)) & 0xFU]);
    }
}

inline void write_hex32(hal::uart_id uart, std::uint32_t value) noexcept
{
    write_str(uart, "0x");
    constexpr const char* k_hex = "0123456789ABCDEF";
    for (int shift = 28; shift >= 0; shift -= 4)
    {
        hal::uart_put_char(uart, k_hex[(value >> static_cast<unsigned>(shift)) & 0xFU]);
    }
}

class suite_runner
{
public:
    suite_runner(hal::uart_id uart, const char* suite_name) noexcept
        : m_uart(uart)
        , m_suite(suite_name)
    {
    }

    void banner(const char* title) noexcept
    {
        write_str(m_uart, "\r\n=== ");
        write_str(m_uart, title);
        write_str(m_uart, " ===\r\n");
    }

    bool record(const char* case_name, bool pass) noexcept
    {
        ++m_total;
        if (pass)
        {
            ++m_passed;
        }
        write_str(m_uart, "MSOS_CASE:");
        write_str(m_uart, m_suite);
        write_str(m_uart, ":");
        write_str(m_uart, case_name);
        write_str(m_uart, pass ? ":PASS\r\n" : ":FAIL\r\n");
        return pass;
    }

    void record_skip(const char* case_name, const char* reason) noexcept
    {
        write_str(m_uart, "MSOS_CASE:");
        write_str(m_uart, m_suite);
        write_str(m_uart, ":");
        write_str(m_uart, case_name);
        write_str(m_uart, ":SKIP (");
        write_str(m_uart, reason);
        write_str(m_uart, ")\r\n");
    }

    void metric_u32(const char* name, std::uint32_t value, const char* unit) noexcept
    {
        write_str(m_uart, "MSOS_METRIC:");
        write_str(m_uart, m_suite);
        write_str(m_uart, ":");
        write_str(m_uart, name);
        write_str(m_uart, "=");
        write_u32(m_uart, value);
        write_str(m_uart, ":");
        write_str(m_uart, unit);
        write_str(m_uart, "\r\n");
    }

    void metric_i32(const char* name, std::int32_t value, const char* unit) noexcept
    {
        write_str(m_uart, "MSOS_METRIC:");
        write_str(m_uart, m_suite);
        write_str(m_uart, ":");
        write_str(m_uart, name);
        write_str(m_uart, "=");
        write_i32(m_uart, value);
        write_str(m_uart, ":");
        write_str(m_uart, unit);
        write_str(m_uart, "\r\n");
    }

    [[nodiscard]] bool summarize() noexcept
    {
        const bool all_pass = (m_passed == m_total) && (m_total > 0U);
        write_str(m_uart, "MSOS_SUMMARY:");
        write_str(m_uart, m_suite);
        write_str(m_uart, ":pass=");
        write_u32(m_uart, m_passed);
        write_str(m_uart, ":total=");
        write_u32(m_uart, m_total);
        write_str(m_uart, ":result=");
        write_str(m_uart, all_pass ? "PASS\r\n" : "FAIL\r\n");
        return all_pass;
    }

    [[nodiscard]] std::uint32_t passed() const noexcept
    {
        return m_passed;
    }

    [[nodiscard]] std::uint32_t total() const noexcept
    {
        return m_total;
    }

private:
    hal::uart_id m_uart;
    const char* m_suite;
    std::uint32_t m_passed{0U};
    std::uint32_t m_total{0U};
};

[[nodiscard]] inline std::uint32_t fnv1a_32(const std::uint8_t* data, std::size_t len) noexcept
{
    std::uint32_t hash = 2166136261U;
    for (std::size_t i = 0U; i < len; ++i)
    {
        hash ^= data[i];
        hash *= 16777619U;
    }
    return hash;
}

} // namespace hephaestus::hw_test
