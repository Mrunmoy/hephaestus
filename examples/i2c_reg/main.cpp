// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

int main()
{
    hephaestus::hal::rcc_enable_i2c_clock(hephaestus::hal::i2c_id::i2c1);
    hephaestus::hal::i2c_config cfg{};
    cfg.id = hephaestus::hal::i2c_id::i2c1;
    hephaestus::hal::i2c_init(cfg);
    const std::uint8_t reg = 0x00U;
    std::uint8_t value = 0U;
    const hephaestus::hal::i2c_error rc =
        hephaestus::hal::i2c_write_read(cfg.id, 0x50U, &reg, 1U, &value, 1U);
    if (rc == hephaestus::hal::i2c_error::ok || rc == hephaestus::hal::i2c_error::nack ||
        rc == hephaestus::hal::i2c_error::timeout)
    {
        return 0;
    }
    return hephaestus::hal::i2c_error_to_status(rc) == 0 ? 1 : 1;
}
