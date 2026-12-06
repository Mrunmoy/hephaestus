// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Mock I2C implementation for host-side testing.
// Replaces hal/src/stm32f407zgt6/i2c.cpp at link time.

#include "hephaestus/hal/i2c.hpp"
#include "mock_registers.hpp"

namespace hephaestus
{
namespace hal
{
// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint8_t k_i2c_count = 3;

bool is_valid_i2c_id(i2c_id id)
{
    return static_cast<std::uint8_t>(id) < k_i2c_count;
}
} // namespace

void i2c_init(const i2c_config& config)
{
    if (!is_valid_i2c_id(config.id))
    {
        return;
    }

    ::hephaestus::test::g_i2c_init_calls.push_back({
        static_cast<std::uint8_t>(config.id),
        static_cast<std::uint8_t>(config.speed),
        config.analog_filter,
        config.digital_filter_coeff,
    });
}

i2c_error i2c_write(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (length > 0 && data == nullptr)
    {
        return i2c_error::invalid;
    }

    ::hephaestus::test::g_i2c_write_calls.push_back({
        static_cast<std::uint8_t>(id),
        addr,
        length,
    });
    return static_cast<i2c_error>(::hephaestus::test::g_i2c_return_error);
}

i2c_error i2c_read(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (length > 0 && data == nullptr)
    {
        return i2c_error::invalid;
    }

    ::hephaestus::test::g_i2c_read_calls.push_back({
        static_cast<std::uint8_t>(id),
        addr,
        length,
    });

    // Fill data from injectable buffer
    if (data)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            if (::hephaestus::test::g_i2c_rx_read_pos < ::hephaestus::test::g_i2c_rx_data.size())
            {
                data[i] =
                    ::hephaestus::test::g_i2c_rx_data[::hephaestus::test::g_i2c_rx_read_pos++];
            }
            else
            {
                data[i] = 0;
            }
        }
    }

    return static_cast<i2c_error>(::hephaestus::test::g_i2c_return_error);
}

i2c_error i2c_write_read(i2c_id id, std::uint8_t addr, const std::uint8_t* tx_data,
                         std::size_t tx_length, std::uint8_t* rx_data, std::size_t rx_length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (tx_length > 0 && tx_data == nullptr)
    {
        return i2c_error::invalid;
    }
    if (rx_length > 0 && rx_data == nullptr)
    {
        return i2c_error::invalid;
    }

    ::hephaestus::test::g_i2c_write_read_calls.push_back({
        static_cast<std::uint8_t>(id),
        addr,
        tx_length,
        rx_length,
    });

    // Fill rx_data from injectable buffer
    if (rx_data)
    {
        for (std::size_t i = 0; i < rx_length; ++i)
        {
            if (::hephaestus::test::g_i2c_rx_read_pos < ::hephaestus::test::g_i2c_rx_data.size())
            {
                rx_data[i] =
                    ::hephaestus::test::g_i2c_rx_data[::hephaestus::test::g_i2c_rx_read_pos++];
            }
            else
            {
                rx_data[i] = 0;
            }
        }
    }

    return static_cast<i2c_error>(::hephaestus::test::g_i2c_return_error);
}

void i2c_write_async(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length,
                     i2c_callback_fn callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }
    if (data == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }

    ::hephaestus::test::g_i2c_write_calls.push_back({
        static_cast<std::uint8_t>(id),
        addr,
        length,
    });

    ++::hephaestus::test::g_i2c_async_write_count;
    ::hephaestus::test::g_i2c_async_callback = reinterpret_cast<void*>(callback);
    ::hephaestus::test::g_i2c_async_arg = arg;

    // Immediately invoke callback
    if (callback)
    {
        callback(arg, static_cast<i2c_error>(::hephaestus::test::g_i2c_return_error));
    }
}

void i2c_read_async(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length,
                    i2c_callback_fn callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }
    if (data == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }

    ::hephaestus::test::g_i2c_read_calls.push_back({
        static_cast<std::uint8_t>(id),
        addr,
        length,
    });

    // Fill data from injectable buffer
    if (data)
    {
        for (std::size_t i = 0; i < length; ++i)
        {
            if (::hephaestus::test::g_i2c_rx_read_pos < ::hephaestus::test::g_i2c_rx_data.size())
            {
                data[i] =
                    ::hephaestus::test::g_i2c_rx_data[::hephaestus::test::g_i2c_rx_read_pos++];
            }
            else
            {
                data[i] = 0;
            }
        }
    }

    ++::hephaestus::test::g_i2c_async_read_count;
    ::hephaestus::test::g_i2c_async_callback = reinterpret_cast<void*>(callback);
    ::hephaestus::test::g_i2c_async_arg = arg;

    if (callback)
    {
        callback(arg, static_cast<i2c_error>(::hephaestus::test::g_i2c_return_error));
    }
}
void i2c_slave_init(i2c_id id, std::uint8_t own_addr, i2c_slave_rx_callback_fn rx_callback,
                    i2c_slave_tx_callback_fn tx_callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }

    ::hephaestus::test::g_i2c_slave_init_calls.push_back({
        static_cast<std::uint8_t>(id),
        own_addr,
        reinterpret_cast<void*>(rx_callback),
        reinterpret_cast<void*>(tx_callback),
        arg,
    });
    ::hephaestus::test::g_i2c_slave_rx_callback = reinterpret_cast<void*>(rx_callback);
    ::hephaestus::test::g_i2c_slave_tx_callback = reinterpret_cast<void*>(tx_callback);
    ::hephaestus::test::g_i2c_slave_arg = arg;
}

void i2c_slave_enable(i2c_id id)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }
    ++::hephaestus::test::g_i2c_slave_enable_count;
    ::hephaestus::test::g_i2c_slave_active = true;
}

void i2c_slave_disable(i2c_id id)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }
    ++::hephaestus::test::g_i2c_slave_disable_count;
    ::hephaestus::test::g_i2c_slave_active = false;
}

} // namespace hal
} // namespace hephaestus
