// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/i2c.hpp"

#include "hephaestus/drivers/i2c_driver.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{
// F746 has no BDMA; I2C4 runs polled or on DMA1 like I2C1..I2C3 (RM0385 Table 25).
hephaestus::drivers::stm32_i2c_v2 s_i2c{hephaestus::drivers::k_stm32f746_i2c_desc,
                                        hephaestus::soc::env()};

static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_i2c_v2>);
} // namespace

namespace hephaestus
{
namespace hal
{

void i2c_init(const i2c_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_i2c.init(config, g_apb1_clock);
}

i2c_error i2c_write(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length)
{
    return s_i2c.write(id, addr, data, length);
}

i2c_error i2c_read(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length)
{
    return s_i2c.read(id, addr, data, length);
}

i2c_error i2c_write_read(i2c_id id, std::uint8_t addr, const std::uint8_t* tx_data,
                         std::size_t tx_length, std::uint8_t* rx_data, std::size_t rx_length)
{
    return s_i2c.write_read(id, addr, tx_data, tx_length, rx_data, rx_length);
}

void i2c_write_async(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length,
                     i2c_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc =
        s_i2c.write_async(id, addr, data, length, callback, arg);
}

void i2c_read_async(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length,
                    i2c_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc =
        s_i2c.read_async(id, addr, data, length, callback, arg);
}

void i2c_slave_init(i2c_id id, std::uint8_t own_addr, i2c_slave_rx_callback_fn rx_callback,
                    i2c_slave_tx_callback_fn tx_callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc =
        s_i2c.slave_init(id, own_addr, rx_callback, tx_callback, arg);
}

void i2c_slave_enable(i2c_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_i2c.slave_enable(id);
}

void i2c_slave_disable(i2c_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_i2c.slave_disable(id);
}

} // namespace hal
} // namespace hephaestus

extern "C" void i2_c1_ev_irq_handler()
{
    s_i2c.handle_irq(0U);
}
extern "C" void i2_c1_er_irq_handler()
{
    s_i2c.handle_irq(0U);
}
extern "C" void i2_c2_ev_irq_handler()
{
    s_i2c.handle_irq(1U);
}
extern "C" void i2_c2_er_irq_handler()
{
    s_i2c.handle_irq(1U);
}
extern "C" void i2_c3_ev_irq_handler()
{
    s_i2c.handle_irq(2U);
}
extern "C" void i2_c3_er_irq_handler()
{
    s_i2c.handle_irq(2U);
}
extern "C" void i2_c4_ev_irq_handler()
{
    s_i2c.handle_irq(3U);
}
extern "C" void i2_c4_er_irq_handler()
{
    s_i2c.handle_irq(3U);
}
