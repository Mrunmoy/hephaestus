// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 uses I2C v2 (TimingR / ISR / ICR) which is not yet brought up.
// Return explicit failure codes rather than misleading i2c_error::ok (DRV-02).

#include "hephaestus/hal/i2c.hpp"

namespace hephaestus
{
namespace hal
{

void i2c_init(const i2c_config& /* config */) {}

i2c_error i2c_write(i2c_id /* id */, std::uint8_t /* addr */, const std::uint8_t* /* data */,
                    std::size_t /* length */)
{
    return i2c_error::invalid;
}

i2c_error i2c_read(i2c_id /* id */, std::uint8_t /* addr */, std::uint8_t* /* data */,
                   std::size_t /* length */)
{
    return i2c_error::invalid;
}

i2c_error i2c_write_read(i2c_id /* id */, std::uint8_t /* addr */,
                         const std::uint8_t* /* tx_data */, std::size_t /* tx_length */,
                         std::uint8_t* /* rx_data */, std::size_t /* rx_length */)
{
    return i2c_error::invalid;
}

void i2c_write_async(i2c_id /* id */, std::uint8_t /* addr */, const std::uint8_t* /* data */,
                     std::size_t /* length */, i2c_callback_fn callback, void* arg)
{
    if (callback != nullptr)
    {
        callback(arg, i2c_error::invalid);
    }
}

void i2c_read_async(i2c_id /* id */, std::uint8_t /* addr */, std::uint8_t* /* data */,
                    std::size_t /* length */, i2c_callback_fn callback, void* arg)
{
    if (callback != nullptr)
    {
        callback(arg, i2c_error::invalid);
    }
}

void i2c_slave_init(i2c_id /* id */, std::uint8_t /* own_addr */,
                    i2c_slave_rx_callback_fn /* rx_callback */,
                    i2c_slave_tx_callback_fn /* tx_callback */, void* /* arg */)
{
}

void i2c_slave_enable(i2c_id /* id */) {}

void i2c_slave_disable(i2c_id /* id */) {}

} // namespace hal
} // namespace hephaestus
